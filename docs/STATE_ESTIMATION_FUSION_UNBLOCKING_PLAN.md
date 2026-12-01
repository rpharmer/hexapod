# Fusion: research review and implementation plan

**Delivery-priority decision — 2026-10-21:** use the
[practical fusion delivery plan](PRACTICAL_FUSION_DELIVERY_PLAN.md) for the next
product implementation batches. The user agreed that useful bounded local
fusion need not wait for complete long-history posterior qualification. This
document remains the research/evidence record; its original equations, gates,
failed results and sealed F are preserved. The fault-cavity candidate was run
under that cap and has stopped: both frozen cost rules fail, and the block
size is not enlarged. It is not an automatic prerequisite for delivery.
No production code, default or authority changes in this planning batch.

**Practical track — 2026-10-21:** the bounded local estimator meets the
matched-noise accuracy and idle/sim-walk latency checks, and it stays out of
`RobotRuntime`. Twice-variance range noise misses the 0.90 coverage lower
bound (**0.854**). That interval was not widened; `uncertainty_qualified` is
fixed false. Research gates, sealed F, and the 50 ms research claim are
unchanged. Details are in the practical delivery plan.

**Current continuation — 2026-10-21 (§§42–47):** joint model-at-root/history
sampling passes the unchanged 24+8 short screen, but has no demonstrated long
precision-per-CPU advantage. The completed four-request, fourfold-retained
resolution rung lowers long CDF numerical-SE diagnostics to roughly **0.029**,
still above **0.005**. Exact complete-path memoization passes all **73**
mechanical replays with **38–40%** less long-history CPU work and identical
samples. The separate conditional-model normalization foundation and sampler
adapter now pass independent safety builds. The conditional reference exporter,
original-equation export replay and joint normalizer/functional batch-means
uncertainty are implemented (§46.6). Its fixed **24/24 + 8/8** short screen passes;
both long exports replay exactly but miss precision (**0.02953 / 0.02657** vs
**0.005**). Independent covariance/exploration audits do not qualify them.
The exact small fault-cavity algebra passed **2,141** checks in three
independent build modes (§47). Its later original-model comparisons match the
restarts that were run, and its frozen two-packet forecast fails both cost
rules (§47.3). The adapter stays unconnected. That candidate is stopped. The repaired
measurement-subspace blocked sampler was rescreened the same day:
**24/24 complete, 0/24 pass**, worst mean/refSD **6.42**, worst CDF **0.584**
(`/var/tmp/hexapod-joint-proposal-subspace-chain-repaired-20261021-01/`).
A different research method needs an explicit new authorization. Older
dated summaries below describe their own frozen batches, not
the latest implementation status. Production, the 50 ms gate and F remain
unchanged; long reference qualification is still open.

Date: **2026-10-19**. Status: **B/C1/D0/D1/E done as contracts/diagnostics;
D1-screen v1 and v2 both 0/24 FAIL; the new bounded nonlinear-input / exact-motion
filter reaches 24/24 development accuracy with an explicit doubled computational
budget (§16). Exact storage/runtime work (§§17–20) makes the explicit one-label
candidate substantially faster; optimized sustained runs commit every input,
but still have 27/0/21 late completions. Long-history repeats (§21) expose
unstable model-evidence weights; a common-start coupling pilot (§22) passes
the short screen but worsens long CDF dispersion and is rejected. Indexed
substreams (§23) fail the unchanged short CDF gate (23/24) and are rejected
before a long campaign. §24 resolves the frozen histories: f512 model-weight
SD is 0.260/0.307 with ancestor collapse to one. A separate coupled-resampling
trial passes 24/24 + 8/8 and improves long CDF SD to 0.223/0.285, so it is
retained as promising, not qualified: f512 weights and single-ancestor
collapse remain. A separate one-move prior-proposal rejuvenation (§25) fails
the short CDF gate at 22/24. Redrawing proposal labels, instead of reusing the
old path's label uniforms, still fails 22/24 (worst CDF 0.0586) and is
rejected before a long run. Eight evidence replicas per model (§26) cut f512
weight SD only to **0.207/0.164**, missing the predeclared fourfold target, so
that budget path stops. Full
deadline/uncertainty qualification still fails; F sealed. A 2026-10-20 review identified
output-marginal and node-weight accounting defects in those fast exports;
their failures do not yet establish a method-class limitation. The persistent
test interface and exact block-algebra speedup are implemented (§15.6). Software work
continues under the existing gates and the user's subsequent-batch authorization.**

**2026-10-20 reference audit (§27):** an evidence-weighted 32-run short-case
pool and two independently seeded, fully trace-validated MCMC calculations
agree within **0.01284 CDF**. The historical indexed miss is reference-sensitive
(0.06543 against the frozen reference; 0.04610 against the new MCMC average).
No old score is changed: reference uncertainty remains material near 0.05.
New exact finite-state controls separate full-history support refresh from
model-evidence correction. Within-model moves alone do not repair old model
weights. Continuous full-history integration remains the next implementation,
not a claimed result. Production, defaults and F are unchanged.

**Latest completed batch (§§29–30):** the continuous whole-history PG/Gibbs
transition is now implemented, with a separate full-future ancestor-sampling
option. PGAS clears **24/24 + 8/8** short comparisons (worst mean **0.08259 SD**,
CDF **0.03125**); ordinary PG's narrow pilot miss is preserved. Eight scoped
CTest targets and independent Release/sanitizer controls pass. This is an
offline numerical milestone, not a live or f512 pass. The exact chronological
likelihood adapter in §31 is the next batch; production and F remain unchanged.

**2026-10-21 continuation (§§31–35):** chronological replay and the exact
incremental boundary now preserve all 393,216 original-source comparisons
through f64 and exercise complete f512 inputs/labels. The wide PGAS kernel's
initial/typed-reader versions pass the same-stream pilot and full 24+8 short
screen unchanged. Long input preflights now handle both established checksum
formats; two earlier pre-sampling admission failures remain recorded. Final
binary admission and both long cost pilots are complete below. Eighteen focused CTests and
independent Release/sanitizer checks pass; no long-reference, mixing, coverage
or 50 ms worker qualification follows. Exact MH-AS has finite proof controls
only and is not connected to the continuous sampler. The latest finite extension
also verifies a joint model-at-root trajectory factorization; see §37.

This is the working plan requested after the literature review. It supplements
the [campaign log](STATE_ESTIMATION_FUSION_CAMPAIGN.md) and
[promotion status](STATE_ESTIMATION_FUSION_PROMOTION_STATUS.md); their frozen
reports and historical pass/fail decisions remain authoritative evidence.
The current tree is dirty on `bee95cd4b87831ef6c807e8f270130232448fa9a`.
That commit alone does not identify the implementation reviewed here.

The goal is useful, uncertainty-aware velocity and ground-relative height
fusion within the existing server, sensor and asynchronous-worker architecture.
The plan separates an offline reference from a bounded online estimator.
All initial work is software-only. Physical validation, production activation
and confidence/control authority remain separate later decisions.

Start with the [immediate implementation sequence](#11-immediate-implementation-sequence).
Use the [batch tracker](#3-work-breakdown-and-dependencies) for progress,
the [research conclusion](#1-research-conclusion) for rationale, and the
[primary sources](#13-primary-sources-and-how-they-apply) for the literature.

## 1. Research conclusion

The problem is recognizable in the estimation literature. We are combining
nonlinear shared sensor uncertainty, a mixture of calibration alternatives,
revisable packet faults, delayed/overlapping exposures and a growing trajectory.
Accurately integrating that entire posterior is harder than producing a useful
current motion estimate. Neither the literature nor the current results imply
that practical fusion is impossible.

The recommended change is in how computation is organized:

1. Establish a sufficiently resolved, independently checked offline reference.
2. Remove avoidable integration variance using exact marginalization.
3. Investigate a measurement-subspace representation of the same probability law.
4. Build sparse, bounded online inference and measure its approximation error.
5. Qualify accuracy, calibration, availability and deadlines separately before
   granting any estimator authority.

Keeping an explanation in the probability model does not require maintaining
one explicit computational branch for every historical explanation. Conversely,
a compact representation or a converged optimizer is not proof that its
reported uncertainty is accurate.

### 1.1 What is currently established

From [promotion status, section 15](STATE_ESTIMATION_FUSION_PROMOTION_STATUS.md#15-grouped-diagnostics-and-variance-reduced-integration--2026-10-19):

| Complete development screen | f4 | f8 | f16 | Total |
| --- | ---: | ---: | ---: | ---: |
| Stratified inputs and four-label analytic sum | 8/8 | 8/8 | 4/8 | 20/24 |
| Above with antithetic input pairs | 8/8 | 8/8 | 6/8 | 22/24 |
| Above with shifted-net inputs | 8/8 | 8/8 | 5/8 | 21/24 |

All 72 requests complete and all mean checks pass. No method passes the whole
distribution screen. These reuse four development histories; numerical
repetitions and alternative algorithms are not new independent truth histories.
The bounded proposal/point-set family is stopped.

The two antithetic CDF misses are approximately **0.0678 / 0.0721** against
**0.05**. Candidate grouped standard-error diagnostics are **0.0241 / 0.0413**.
Reference CDF batch-SE diagnostics on failed axes are approximately
**0.0103–0.0129**, and reference `mixing_qualified` remains false. These are
diagnostics, not rigorous bounds, proof that the reference is wrong, or reasons
to change a failed score.

The synthetic fixture advances 20 ms per frame: f16 spans about **0.32 s** and
f64 about **1.28 s**. Those are useful numerical screens, not operational
long-duration qualification. The complete continuous representation has 102
Gaussian coordinates at f16; the current motion-collapsed representation has
34 nonlinear input coordinates plus discrete fault uncertainty.

At the start of this plan, verification was 54/54 focused contracts and 11,103
integrator checks in release/sanitized builds. Those historical results belong
to that implementation. Current continuation verification is recorded in §16.7.

### 1.2 Why the problem is difficult

**History growth.** Six prior alternatives and 16 retained binary packet labels
give `6 * 2^16 = 393,216` possible node/history combinations before integrating
continuous uncertainty. Missing packets contribute no label. Switching models
have long been known to develop exponentially growing explicit Gaussian-mixture
representations [R1]. This is a representation problem, not a requirement to
enumerate those branches with every inference algorithm.

**Strong coupling.** Motion can be integrated analytically conditional on inputs
and labels, but doing so couples the remaining labels through the shared
trajectory. Conversely, retaining motion allows exact local fault summation,
but increases continuous dimension. Our earlier controls showed that fixing
labels greatly improved f16 importance sampling, while merely making geometry
affine did not. At f64, nonlinear dependence was also problematic. See the
[existing uncertainty comparison](STATE_ESTIMATION_FUSION_CAMPAIGN.md#joint-batch-uncertainty-and-fault-label-separation--2026-10-17).

**Weight concentration.** High-dimensional importance/particle methods can
require rapidly increasing samples as likelihood information concentrates [R2].
The relevant quantity is not state dimension alone. This supports the observed
failure pattern, but is not a theorem about our exact sample requirement. More
particles, temperatures or proposal components are not the default next step.

**Real ambiguity.** In a simplified optical-flow model,
`flow = scale * velocity / height + rotation contribution + bias`.
Different combinations can explain similar observations. Range, excitation and
independent orientation information can constrain that ambiguity. The current
matched-model integration misses cannot be blamed on physical sensors; the
synthetic posterior itself is the target that must be calculated accurately.

**Numerical reference uncertainty.** A candidate/reference difference includes
error from both computations. Near-one R-hat does not establish convergence or
accurate tail/CDF estimates; diagnostics must target the scored functionals
[R3]. A broad physical posterior and an inaccurate numerical integral are
different issues and must have different diagnostics.

**Past implementation defects.** Some earlier experiments reapplied evidence,
used wrong conditional laws or substituted nominal worker inputs. The repairs
in [section 13](STATE_ESTIMATION_FUSION_PROMOTION_STATUS.md#13-correctness-repair-after-independent-review--2026-10-19)
remain prerequisites. Rejection of those implementations does not reject the
underlying filtering/smoothing literature.

### 1.3 What established systems teach us

PX4 uses an error-state EKF, a delayed fusion horizon, sensor buffers and forward
propagation to the current time [R4]. Fixed-lag smoothing limits active history
and summarizes older information [R5]. Consistency-aware marginalization is
necessary to avoid manufacturing information in unobservable directions [R6].
These are architectural precedents, not evidence that their implementations or
settings can be transplanted unchanged into this robot.

The original packet fault law already permits exact local summation given the
continuous path [R7]:

```text
p(y | x, node) = product_packet [
    (1 - p_fault) * L_good(packet | x, node)
  + p_fault       * L_fault(packet | x, node)
]
```

One indicator is shared by both camera axes. This identity uses the current
independent packet-label prior and conditional camera-noise assumptions. A
future persistent-fault or correlated-camera model would require a newly
derived factorization, not reuse of this product by assumption.

This representation has already been implemented in
`relative_navigation_local_mixture_batch.hpp`. Direct and annealed global
Gaussian importance proposals still concentrated weights. Repeating that
experiment is not the new direction. Mixture-aware optimization [R8] and
curvature [R9] help computation but do not make a MAP point or inverse Hessian
equal to the full posterior.

### 1.4 Sensor and product implications

- Foot switches indicate contact; they do not measure joint angles or prove
  no slip. The current servo command echoes must not become encoder
  measurements. Contact-aided InEKF literature uses measured kinematics [R10].
- Sonar/range constrain ground-relative geometry under a declared surface and
  mounting model. Shared height/attitude uncertainty must remain correlated
  with optical flow; do not fuse a derived velocity and its source evidence
  as independent observations.
- Gyro, accelerometer, magnetometer and barometer provide different constraints;
  an IMU's axis count is not a count of independent displacement observations.
  Module orientation and its underlying raw signals may share evidence.
- Rail voltage/current and commanded kinematics can inform health or a declared
  actuator model; they are not direct velocity or pose measurements.
- The first useful outputs should be velocity and ground-relative height, with
  availability and uncertainty per output. Absolute heading/position and every
  calibration parameter need not be simultaneously observable. Retain the
  original full-distribution tests as diagnostics and historical gates.
- Matrix ToF remains in its [deferred plan](MATRIX_TOF_TERRAIN_FUSION_PLAN.md).
  Additional geometry might improve observability but is not a prerequisite
  for the software work below.

## 2. Scope and decision rules

The existing physical prior, six nodes, fault law, shared correlations,
domain restrictions and sensor noise remain the reference model. Analytic
marginalization preserves alternatives; it does not select a winning history.
New nonlinear or fixed-lag approximations must be explicitly identified and
measured. They are not silently substituted into the reference.

Retain these established gates:

| Quantity | Existing requirement |
| --- | --- |
| Mean comparison | At most 0.25 reference standard deviations |
| Truth-CDF comparison | At most 0.05 absolute error; left and right limits at atoms |
| Log evidence | At most 0.1 nat where an exact evidence oracle is declared |
| Conditional-state budget | At most 300,000 reserved states per applicable request |
| Current joint-proposal screen | 256 input attempts/source node, 1,536 total; 180 s/request |
| Observation-worker freshness | Existing 50 ms contract; never replaced by an offline timeout |
| Production authority | Defaults unchanged; confidence/control remain off |

Keep the frozen L' result failed and the physics v16 fixture unchanged. Never
combine favorable repetitions across methods, count dependent descendants as
independent samples, omit failed requests from denominators, or hide an
unresolved distribution behind a finite mean.

New reference precision and product utility criteria are prospective criteria
for new reports. They do not revise old gates. A fixed-lag approximation cannot
claim the old exact-history contract simply because it passes new utility tests.
Any eventual change to the product's qualification requirements needs an
explicit recorded decision before authority changes.

## 3. Work breakdown and dependencies

| Batch | Deliverable | Dependency | Status |
| --- | --- | --- | --- |
| A | Reference-resolution audit and executable experiment manifest | Existing frozen artifacts | Partial (reference SE diagnostics retained; mixing_qualified still false) |
| B | Exact six-node marginalization | A's identity/budget ledger; reference precision work can continue | **Done (dev screen)** — 24/24 reused-history gates; see progress log |
| C1 | Exact measurement-subspace algebra and output reconstruction | Existing original-law controls | **Done (contracts)** — 95,831 algebra checks; log-evidence ≤1.7e-9 |
| C2 | Same-law reduced inference comparison | C1; frozen A manifest | **Rejected as complete** — chart-aware rescreen 0/24; retain C1 algebra |
| D0 | Sparse batch representation and derivative validation | C1/local-mixture controls; can run alongside B | **Contracts pass** — same-law sparse linearize; not a scored accuracy screen |
| D1 | Bounded online approximation and history summary | D0; explicit approximation contract and usable reference | **Contracts pass; screens FAIL** — v1 and `ieks_fault_v1` both 0/24 |
| E | Observability and output-specific uncertainty audit | Can begin on the unchanged model | **Done (diagnostic)** — E0 rank + E1 utility report; not practical fusion |
| F | Held-out accuracy, calibration and runtime qualification | Selected method frozen after A–E | **Sealed** — freeze stub only; held-out not opened |
| G | Observation-worker integration and rollout decision | F passes for the declared surface | Pending |

Reference and representation work may progress independently. Production
promotion may not bypass their unresolved acceptance requirements.

## 4. Batch A — resolve what the reference can tell us

### Implementation

1. Inventory the four frozen histories at f4/f8/f16, source checksums, actual
   dirty-tree source hashes, executable hashes, proposal allocations, stream
   roles and timing/budget declarations. Link the existing variance report and
   complete failure list rather than recapturing stimuli.
2. Produce a reference audit for every scored axis, not only currently failing
   axes: mean, both truth-CDF limits, selected quantiles, node masses and
   materially occupied fault diagnostics. Separate physical posterior spread
   from numerical integration error.
3. Examine independent-chain agreement, rank/folded R-hat, functional ESS and
   autocorrelation-aware error estimates. Preserve `mixing_qualified=false`
   until its declared conditions are met. A matching pair of chains can still
   miss the same mode.
4. Define an independent reference check using a different inference mechanism
   or elimination order, supported by independently derived tiny oracles.
   A different seed in the same implementation is replication, not algorithmic
   independence. C1/C2 can supply that second representation; do not create a
   third unrestricted sampler merely to fill this box.
5. For any new reference run, first freeze a manifest: method, starts, chain
   lengths/warmup, functional probes, seeds, model-evaluation/state limits,
   wall timeout and stopping rule. Use existing applicable reference limits;
   600 s offline, where already applicable, never implies worker eligibility.
   If the required precision does not fit, report unresolved rather than
   automatically extending chains.

### Precision and acceptance

- Proposed new reference target: CDF numerical-SE diagnostic at most **0.005**
  on every declared probe, one tenth of the existing 0.05 gate. This is a
  prospective precision target, not a rigorous error bound or a changed gate.
- Predeclare an uncertainty-aware comparison across all tested probes, including
  multiplicity and candidate/reference dependence. Do not apply independent
  error formulas to shared streams or use an IID interval for correlated draws.
- Export three diagnostic conclusions: resolved agreement, resolved disagreement,
  or numerically unresolved. Preserve the original binary frozen score beside
  this classification; an inconclusive comparison is not a pass.
- Tiny independent linear/mixture oracles must verify probability normalization,
  moments, covariance, CDF limits and evidence before new long reference work.

Outputs: an append-only reference-resolution JSON, a frozen run manifest if
new draws are justified, and a per-axis comparison table linked from the log.
Do not overwrite the original references. If a genuine reference defect is
found, version a corrected reference and retain the original comparison.

## 5. Batch B — exact six-node summation

Extend `tests/support/relative_navigation_joint_proposal_integral.hpp` and its
existing test/runner. Add an explicit test-only method selector when implemented;
document it in the component README. This is not a production solver mode.

### Mathematical contract

Let `s` denote a source sampling stratum, `n` a target prior node, `u` the
original standardized input coordinates, and `f_C` the sampled labels outside
the canonical four-label block. Use the full joint proposal:

```text
qbar(u, f_C) = sum_s alpha_s * q_input_s(u) * sum_fB q_fault_s(f_C, f_B | u)

target child weight = pi_n * phi(u) * p_n(f) * L_n(u, f) / qbar(u, f_C)
```

`alpha_s` is the actual allocation fraction. Within each input proposal, retain
actual component allocations too. Input and fault proposals share their source
node, so multiplying separately marginalized input/fault densities is wrong.
Include each target node's domain indicator and its own physical mapping.

### Implementation tasks

1. Separate source-stratum identity from target-node identity in child and group
   records, diagnostics and node ESS calculations.
2. Prepare all six proposals before integration. Validate common coordinate
   dimensions and persistent raw-ID ordering without replacing node-specific
   priors or geometry.
3. For each input/complement sample, evaluate all target-node/block contributions.
   Use normalized original label priors as the source's fault proposal outside
   that source's physical domain. A zero source target must not erase a valid
   different target node. Arithmetic/identity errors withhold the request.
4. Keep antithetic pairs and every descendant in their original statistical
   group. The proposed first comparator uses the existing antithetic/block
   method without shifted nets; freeze that selection before draws.
5. Normalize evidence by **1,536 total attempted inputs**, not 256. Reserve
   **147,456 descendants** (`1536 * 6 * 16`) even when some have zero mass.
   The work increase is analytic evaluations, not independent observations.

### Tests and screen

- Constant-likelihood six-node oracle catches a factor-of-six normalizer error.
- Exact short mixtures test evidence, mean, covariance, node mass and both CDF
  limits; include unequal node weights and unequal input-component allocations.
- Negative controls: separate-marginal denominator, selected-component density,
  block-size divisor, wrong target-node domain and wrong group identity.
- Permutation, raw-ID, missing-packet, pure fault/good, domain-zero, cancellation,
  invalid-input and sanitizer controls.
- After contracts pass, run exactly the existing four histories at f4/f8/f16,
  two fresh numerical repetitions: **24 requests**, 180 s/request, no retries.
  Reserve streams and record complete outcomes before choosing a next method.

Exit: all fixed development gates pass, or retain the measured failure and
identify whether uncertainty is within nodes, between nodes or unresolved by A.
A pass is an offline accuracy result, not runtime or physical qualification.

## 6. Batch C — retain only measurement-visible motion coordinates

This is a new structural experiment, not a claim that fewer dimensions will
automatically solve mixing. It reuses `CollapsedMotionPoint::Packet::h` and
`output_rows`; retain the existing full-motion and collapsed implementations as
independent comparisons. General likelihood-informed reduction is described in
[R11]; this first experiment seeks an exact conditional linear reduction.

### C1: exact algebra

For a fixed original input `u` and node `n`, stack the packet rows:

```text
m ~ N(0, I)                         original Gaussian motion coordinates
y_prediction = a(u,n) + A(u,n) m
x_output     = b(u,n) + B(u,n) m
```

Choose an orthonormal basis `V_r` for the row space of `A`, with orthogonal
complement `V_0`. Then `m = V_r z + V_0 t`, where `z` and `t` are independent
standard Gaussians. The likelihood depends on `z` but not `t`.

```text
y_prediction       = a + A V_r z
E[x_output | u,n,z] = b + B V_r z
Cov[x_output | u,n,z] = B V_0 V_0' B'
```

Integrate `t` analytically. Evaluate the exact local good/fault mixture for each
packet at `z`; no fault sequence is selected or deleted. Recover packet fault
probabilities from conditional responsibilities and integrate those over the
posterior when requested. Do not treat integrated responsibilities as independent
posterior fault labels when reporting joint history probabilities.

With 16 retained two-axis packets, `rank(A) <= 32`. The current 68 motion
coordinates would therefore require at most 32 explicit motion coordinates;
together with 34 input coordinates this is at most 66, versus the original 102.
This is an algebraic bound conditional on this fixture, not a measured runtime
gain. It has more continuous coordinates than the current motion-collapsed
method, but avoids explicit fault-label sampling.

Required controls:

- Exact likelihood identity against full-motion local mixtures and short full
  label enumeration, including correlated camera axes and missing packets.
- Original prior/output moments and full cross-covariances, including uncertainty
  in output directions that measurements never see.
- Full-rank, rank-deficient, no-measurement and nearly dependent-row examples.
  Use stable orthogonal factorizations; no covariance ridge or physical rank
  truncation. Unresolved numerical rank must be reported, not silently removed.
- Node/input-specific bases, deterministic orientation/order conventions and
  reconstruction residuals under the existing algebra tolerances.
- If numerical coordinates change with `u` or `n`, derive the complete target
  and proposal/change-of-variable accounting. Never reuse a previous basis or
  Gaussian conditional as if it were unchanged. Rank transitions need explicit
  treatment before derivative-based moves are permitted.
- Small exact quadrature comparisons for evidence, means, covariance and CDFs;
  wrong-null-covariance and omitted-density-normalizer negative controls.

### C2: inference comparison

After C1, choose and document one target-preserving blocked method for the
reduced representation, reusing the existing audited conditional machinery
where applicable. Validate the whole transition's stationary law on independent
small examples; correct individual conditionals do not establish a correct scan.
Derivative-based proposals require derivative checks and handling of the true
physical domain. Rejected proposals are not silently redrawn prior samples.

Do not revive the failed full-trajectory global Gaussian importance sweep.
Freeze the new method, chain/transition budget, warmup, streams and costs before
the same four-history f4/f8/f16 development comparison. Keep the 300,000
applicable state cap and 180 s development-request timeout. An inability to
achieve resolved accuracy within them is a retained outcome. Report transitions,
likelihood evaluations and functional ESS; a transition is not an independent
input attempt and must not be equated to B's sample budget.

Exit: demonstrate resolved improvement in distribution accuracy and/or cost,
with original-law identities intact. Otherwise retain C1's algebra and stop
this candidate. The direction is promising enough to test, not guaranteed.

## 7. Batch D — sparse and bounded online inference

### D0: sparse batch equivalence, before history retirement

Build a test-local sparse physical-state representation of the existing model.
Use existing trajectory propagation/exposure rendering as the behavioral
reference, with independent derivative/algebra controls.

1. Represent motion and nuisance states at their acquisition knots, with static
   bias/calibration variables retained according to the original law. Keep the
   six node alternatives explicit initially.
2. Represent each process factor and each raw exposure exactly once. An exposure
   may touch several knots; preserve its integration interval and correlations.
3. Use exact local mixture likelihoods. No max-mixture, latest-fault substitution
   or robust-loss/noise-model replacement in this same-law experiment.
4. Replace global finite-difference work with checked local analytic or automatic
   derivatives and sparse solves. Evaluate a numerical backend on these tests
   before adding a production dependency.
5. Match original density and chronological/dense linear oracles before timing.
   Optimizer damping stays in the numerical solve, never in physical R/Q or
   exported uncertainty. Report MAP, posterior mean and uncertainty separately.

This establishes computational structure; it does not certify posterior shape.
It can proceed while reference resolution and B/C experiments run.

### D1: bounded history and uncertainty representation

Define a separately named approximate estimator with a frozen contract before
scoring. A suggested starting representation is a six-node mixture retaining
joint motion/nuisance uncertainty and local sum-mixture factors. Additional
within-node modes must be supported by evidence and a declared bounded
representation; no unlimited mode search or unreported selection.

- Marginalize old states into a joint boundary distribution, retaining all
  separator variables needed by active exposures and static calibration/biases.
- Retain cross-covariance between motion, gyro, height, attitude and flow bias.
  Do not substitute the current posterior as a new prior for already used data.
- Specify how the non-Gaussian boundary is approximated. A single Gaussian is
  a comparator, not an assumed solution; never call that summary exact.
- Keep marginalization linearization anchors/observability conventions explicit.
  Test first-estimate or invariant consistency mechanisms before claiming their
  guarantees apply to this augmented model [R6].
- Node/mode weights require normalized probabilistic accounting. MAP costs alone
  are not evidence. Local Hessian covariance must remain labeled approximate.
- Compare sparse full batch against the bounded estimator at every retirement
  boundary. Separate local nonlinear-update error from history-summary error.
- Derive the lag from exposure span, admitted latency and memory/runtime budget.
  Freeze it before scoring; no increasing lag until a failed fixture passes.

Tests: linear exactness, multimodal tiny cases, persistent bias, delayed and
overlapping exposures, missing data, reorder/duplicate identity, epoch changes,
long stationary intervals, acceleration/turn reversals and no-information
directions. A 50 ms deadline miss must withhold the fresh result without
promoting stale uncertainty, blocking locomotion, or resetting away history.

Exit: bounded memory/work and declared approximation fidelity on development
histories, followed by F. If the old full-distribution gates fail, keep that
failure visible even if output utility improves. A separately scoped velocity/
height product claim requires its own predeclared acceptance and rollout decision.

## 8. Batch E — observability and useful outputs

This audit can begin without new sensor hardware or a new estimator.

1. Compute measurement-only sensitivity/rank and weak directions for stationary,
   straight, lateral, turning and height-changing synthetic motions. Inspect
   prior-whitened geometry too, but do not count a strong prior as sensor
   observability or infer global observability from one local Jacobian.
2. Separate velocity/height uncertainty from scale/bias/heading identification.
   Measure posterior coupling and predictions along weak directions. Preserve
   broad uncertainty where several explanations remain plausible.
3. Use explicitly labeled sensor-ablation diagnostics: flow only, independent
   range, attitude/gyro, and contacts with command-only kinematics. Removing
   an aid defines a diagnostic target; it does not alter frozen acceptance data.
4. Ensure simulated reference or commanded kinematic truth cannot leak into
   hardware estimator inputs. Future encoder-equipped scenarios must be
   distinct from the current command-echo robot.
5. Define per-output validity, freshness, provenance and uncertainty fields.
   A height estimate must not automatically certify yaw or global position.

Output: an observability/utility report identifying which quantities can be
constrained under each declared sensor/motion condition and which remain prior-
dominated. It guides future calibration/excitation work; physical work stays
deferred. Do not add stationary pseudo-measurements solely because command
velocity is zero or foot switches are closed.

## 9. Batch F — qualification on new histories and real runtime budgets

Freeze the chosen implementation and all criteria before opening held-out data.
Keep development replay and genuinely independent simulation trials separate.

### Accuracy and uncertainty

- Retain existing mean/CDF/evidence gates on frozen histories. Compare longer
  histories only when the reference is sufficiently resolved under A.
- Use simulation-based calibration [R12] on new prior-predictive histories.
  Use randomized ranks for atoms, account for chain dependence and avoid
  applying unweighted IID rank tests directly to weighted/correlated samples.
- Test velocity/height error, interval coverage and sharpness, joint coverage,
  recovery after faults/dropout, and predictive residuals. A very broad interval
  must not qualify a useless estimate merely through coverage.
- Predeclare cohort size, independent streams, regime allocation, multiplicity,
  tolerances and stop rules using a power/precision calculation. Do not select
  counts after seeing favorable outcomes; unavailable results stay in denominators.
- Separate matched-model calibration from model-mismatch robustness: wrong range
  offset, surface change, gain/mount/timing error, sustained faults and contact
  slip. These challenge suites do not tune the locked reference noise/prior.

### Runtime and scheduling

- Measure complete request age, queue wait, model construction, solve time and
  publication, plus CPU, memory, p50/p95/p99/max and deadline-miss frequency.
- Exercise expected sensor cadence, asynchronous arrivals, burst/reorder,
  cancellation and contention in the existing worker. Reuse established queue
  tests; add only tests needed for this estimator's history and workload.
- Enforce the existing 50 ms freshness contract. Offline 180/600 s limits do
  not qualify online work. Freeze availability requirements before the run.
- Run a declared software soak long enough to expose unbounded growth and
  accumulated approximation error. Set duration and load in the manifest, not
  by stopping at the first favorable interval.

Exit: accuracy, useful calibrated uncertainty, bounded cost and availability
all pass for the named output surface. An unresolved reference means unresolved
qualification, not a relaxed comparison. Simulated calibration does not validate
real sensor noise, timing or mounting.

## 10. Batch G — integration and authority decision

Reuse the existing observation-only worker, replay and telemetry infrastructure.
The first integration exports method/version, acquisition time, validity,
uncertainty scope, approximation status, deadline outcomes and provenance.
Preserve source/calibration/epoch isolation and no partial-result publication.

Test software consumers with controlled simulation inputs. Navigation or
locomotion must not infer authority from the presence of a finite estimate.
Confidence/control and hardware activation remain off until a separate reviewed
decision records the qualified scope and outstanding physical requirements.

No firmware flash, Pi configuration, sensor capture, robot command, default
change or new physical aiding is part of this plan's initial implementation.

## 11. Immediate implementation sequence

Immediate sequence status:

- [x] B0/B1: exact-node joint proposal density + frozen 24-request screen (pass).
- [x] C1: measurement-row-space / null-covariance identities (contracts pass).
- [x] C2: blocked subspace ESS chart-aware rescreen — **reject as complete** (0/24).
- [ ] A1: freeze independent reference comparison against B results; do not
  rewrite frozen reference or retune 0.05/0.25 development gates.
- [x] D0: sparse factor identity / derivative validation (contracts; structure only).
- [x] D1: bounded online approximation contract (`bounded_knot_summary`, lag=5,
  six-node retirement vs sparse full batch, 50 ms miss withholds fresh result).
  Development accuracy screen and wall-clock 50 ms remain **false**.
- [x] E0: measurement-only sensitivity/rank audit (`measurement_rank_audit_v1`,
  five motion regimes + command-only ablation). Diagnostic only.
- [x] E1: output-scoped coupling + labeled ablations + utility report
  (`output_scoped_observability_v1` /
  `fusion-observability-utility-report-2026-10-19-01.json`). Diagnostic only.
- [x] D1-screen v1: `bounded_knot_summary` — **0/24 FAIL** (mean **3.29**, CDF **0.418**);
  50 ms **16/24**.
- [x] D1-screen v2: `bounded_knot_summary_ieks_fault_v1` — **0/24 FAIL** (mean **3.03**,
  CDF **0.398**); 50 ms **16/24** (f16 **63–68 ms**).
- [ ] F0: held-out remains sealed; freeze stub only.
- [ ] **Hard user decision** on gates vs bounded online (options in progress log).

Record a keep/reject/unresolved decision after each scored method. If B closes
the current CDF screen, prioritize D/F cost and uncertainty qualification; C2
becomes a justified comparator only if reference independence or scaling still
needs it. If B fails, C1/C2 is the next structural experiment. If C2 also fails,
use its measured coupling/rank diagnostics to choose one new direction rather
than restart proposal, temperature or draw-count sweeps.

Future implementation should make reviewable changes in this order: reference
diagnostics; exact-node integration; subspace algebra; reduced inference;
sparse batch; bounded summary; worker qualification. Commit/push only when
requested. Preserve unrelated changes in the current dirty worktree.

## 12. Artifacts and reproducibility

Extend existing test-local helpers and runner/report conventions where possible.
Names for new artifacts/tests must describe their scope; do not imply an
estimator is qualified because a contract test passed.

Each experiment must retain:

```text
Date and batch:
Commit plus dirty source/archive hashes:
Executable, fixture and reference checksums:
Original target identity and representation:
Method, approximation, settings and budget:
Expanded random-role reservations / dependence groups:
Actual inputs, transitions, likelihood calls and reserved states:
Reference precision / functional ESS / numerical error diagnostics:
Every completion, refusal, timeout and failed gate:
Accuracy, physical uncertainty, runtime and authority results separately:
Decision: keep / reject / unresolved / follow-up:
Next bounded experiment and its predeclared stopping rule:
```

Provide a standalone source/dependency manifest and rebuild instructions for
any scored new binary. Run affected contracts and sanitizers, then the focused
fusion suite when shared helpers change. Broaden testing only when the change
touches broader runtime behavior. Documentation-only updates require link and
whitespace checks, not a new numerical campaign.

## 13. Primary sources and how they apply

These sources were reviewed for the accompanying research report. They support
specific mechanisms and limitations; none certifies this project's estimator.

- **[R1]** Murphy, [Switching Kalman Filters](https://www.cs.ubc.ca/~murphyk/Papers/skf.pdf).
  Explicit switching-history mixtures grow exponentially; practical inference
  uses structure or approximation.
- **[R2]** Snyder et al., [Obstacles to High-Dimensional Particle Filtering](https://www.stat.berkeley.edu/~bickel/SBBA2008_submitted.pdf).
  Likelihood concentration drives sample requirements in the analyzed settings;
  dimensionality alone is not a diagnosis of this sampler.
- **[R3]** Vehtari et al., [Rank-normalization, folding, and localization](https://arxiv.org/abs/1903.08008).
  Functional/tail diagnostics and improved R-hat; diagnostics are not convergence
  certificates or deterministic bounds.
- **[R4]** PX4, [Using the navigation filter](https://docs.px4.io/main/en/advanced_config/tuning_the_ecl_ekf).
  Practical error-state filtering, delayed fusion and forward propagation;
  architectural precedent rather than a transplant recommendation.
- **[R5]** GTSAM, [Fixed-lag smoothing](https://borglab.github.io/gtsam/fixedlagsmoother/).
  Bounded active history and marginalization; nonlinear summaries need validation.
- **[R6]** Huai et al., [Consistent Right-Invariant Fixed-Lag Smoother](https://arxiv.org/abs/2102.08596).
  Observability-consistent marginalization; its guarantees cannot be assumed for
  new nuisance/fault factors without analysis.
- **[R7]** Stan, [Finite mixtures](https://mc-stan.org/docs/stan-users-guide/finite-mixtures.html).
  Exact summation of discrete indicators, normalized mixture densities and
  recovery of responsibilities; product-of-mixtures differs from mixture-of-products.
- **[R8]** Pfeifer et al., [Advancing Mixture Models for Least Squares Optimization](https://arxiv.org/abs/2103.02472).
  Exact mixture objectives suitable for optimization; MAP is not posterior integration.
- **[R9]** Korotkine et al., [A Hessian for Gaussian Mixture Likelihoods in Nonlinear Least Squares](https://arxiv.org/abs/2404.05452).
  Mixture-aware curvature; local curvature does not represent all modes.
- **[R10]** Hartley et al., [Contact-Aided Invariant Extended Kalman Filtering](https://arxiv.org/abs/1904.09251).
  Contact/kinematic estimation and observability, with measured joint kinematics.
- **[R11]** Cui et al., [Likelihood-informed dimension reduction](https://arxiv.org/abs/1403.4680).
  Exploiting informed subspaces and analytic integration; the general nonlinear
  approximation is distinct from C1's proposed exact conditional row-space split.
- **[R12]** Talts et al., [Simulation-Based Calibration](https://arxiv.org/abs/1804.06788).
  Algorithm validation across independently simulated histories; not validation
  of the physical model itself.

## 14. Progress log

| Date | Work | Result / next action |
| --- | --- | --- |
| 2026-10-19 | Research report and detailed plan recorded | A–G pending. Existing 22/24 best screen retained; start A0/B0/C1. No implementation or qualification claimed by this documentation change. |
| 2026-10-19 | Weighting defect in rotating fault-block diagnostic | Independent check confirmed sampling density ≠ weight density when the summed fault block rotated with the proposal-component schedule. Not merely a reporting bug. |
| 2026-10-19 | Batch B: exact six-node path | Fixed fault block across sampling groups; evaluate all six target nodes; count descendants as correlated. Production unchanged. Contract suite passed (expert report: 66,789 checks incl. wrong-weight negatives). Frozen 24-request development screen **24/24** with worst CDF **0.0369** (gate 0.05) and worst mean/refSD **0.0925** (gate 0.25). Artifact: `/var/tmp/hexapod-joint-proposal-exact-nodes-20261019-01/` (`passes=24`). Clears this **development screen only** — reused histories, imperfect reference, seconds-scale runtime ≠ 50 ms worker. |
| 2026-10-19 | Batch C1: measurement-subspace algebra | `relative_navigation_measurement_subspace.hpp` + contracts. Fixed-width orthogonal chart (no rank truncation); null output covariance retained; local good/fault mixtures summed. Current host: **95,831** checks, worst conditional log-evidence delta **1.67e-9**, mean **1.3e-13**. Sanitizer hosts also green in expert run (~55,824 cited mid-stream). |
| 2026-10-19 | Batch C2: blocked sampler (first attempt) | Frozen screen `/var/tmp/hexapod-joint-proposal-subspace-chain-20261019-01/`: **24/24 complete, 0/24 pass** (worst mean ~5.46, CDF ~0.65); f16 ~22–45 s. The historical claim that common numerical `z` automatically gives an incorrect target is superseded by §15.5. Sticky finite chains do not prove a coordinate defect. |
| 2026-10-19 | Batch C2: node bridge (historical implementation) | `/var/tmp/hexapod-joint-proposal-subspace-chain-20261019-03/`: **24/24 complete, 0/24 pass**, mean 5.02 / CDF 0.64. The 2026-10-20 review found row-wise null draws instead of one shared null vector. Retain the results but withdraw them as a valid rejection of the repaired bridge; see §15.5. |
| 2026-10-21 | Batch C2: repaired bridge rescreen | `/var/tmp/hexapod-joint-proposal-subspace-chain-repaired-20261021-01/`: **24/24 complete, 0/24 pass**. Worst mean/refSD **6.42**, worst CDF **0.584**. Best mean **0.466**, best CDF **0.163**. Gates remain 0.25 and 0.05. f16 wall about 37–68 s. No run reported an internal failure. **20/24** runs give at least one node probability **0**. `h0-drift-f4-r0` still fails with all six nodes occupied (vy **1.87** reference SD). Node changes are rare (about **0.3–11%** of scans). The same binary's Gaussian stationarity contracts pass (**9,762** checks), so the transition matches an exact Gaussian oracle. The shared-null repair does not clear the development screen, and the frozen 128/256 scan budget is not raised. |
| 2026-10-19 | Batch D0: sparse batch structure | `LatentTrajectory::processBlocks()`; `relative_navigation_sparse_batch.hpp` knot-blocked variables + FD-refined per-exposure supports; exact local mixtures; `linearizeSparseBatch` matches dense cost/grad/Hessian; crippled-support negative; pure-Gaussian Newton direction identity; missing-profile skips inactive factors. Contracts **8907** checks (`test_relative_navigation_sparse_batch`). f4 Hessian fill ~0.92; f8 fill ~0.83 with 222/432 prediction columns. **Not** a posterior-shape or 50 ms claim. |
| 2026-10-19 | Batch D1: bounded history | Frozen name `bounded_knot_summary`. Lag from exposure span 40 ms + admitted freshness 50 ms at 20 ms acquisition → **lag_intervals=5** (static knot 0 + recent window). Six-node prior normalization stores MAP costs but does not use them as weights. Quadratic Schur boundary matches sparse full-batch joint marginal at retirement (worst |Schur−joint| **6.8e-13** on f8); conditional-without-cross ≠ marginal (worst gap **0.24**). Gaussian mode≠mixture mean in 1-D counterexample (gap **1.37**). 50 ms deadline miss withholds fresh result; identity/epoch change does not reset history. Contracts **494** checks (`relative_navigation_bounded_history_contracts`). Explicitly: `development_screen_passed=false`, `deadline_wall_clock_achieved=false`, `exact_mixture=false`, no confidence/control. Production unchanged. |
| 2026-10-19 | Batch E0: measurement rank audit | Frozen name `measurement_rank_audit_v1`, rank tol **1e-8·max\|λ\|**. Jacobi spectrum of measurement information (= posterior curvature − I) vs prior-whitened. Five synthetic motions (stationary/straight/lateral/turning/height_change) at f4: measurement rank **8**/30, prior-dominated fraction **~0.73**, command-only ablation measurement rank **0**. Stochastic-drift development f4: rank **8**, prior-dominated **~0.77**. Contracts **60** checks. No authority/accuracy/50 ms claim. |
| 2026-10-19 | Batch E1: output-scoped utility | Frozen name `output_scoped_observability_v1` before scoring. Physical FD Jacobian at final knot; velocity_height vs scale_bias_heading coupling; ablations `flow_only` / `independent_range_diagnostic` / `attitude_gyro_diagnostic` / `contacts_command_only`. Per-output validity/freshness/provenance/uncertainty_scoped fields; height never certifies yaw. Flow-only f4: VH prior-dominated **4**/15, constrained **11**/15; worst cross-group abs **3.01e-5**, cross/VH-internal **1.16**. Independent-range constrains height in **5**/5 regimes; attitude/gyro diagnostic constrains **25** attitude/gyro fields; command-only rank **0**. Truth excluded from estimator inputs. Report: `docs/testing-baselines/hardware/fusion-observability-utility-report-2026-10-19-01.json`. Combined E0+E1 contracts **751** checks. Diagnostic only — not practical fusion. |
| 2026-10-19 | Batch F0: held-out freeze stub | `fusion-held-out-freeze-2026-10-19-01.json`: **`held_out_opened=false`**. Retains 0.25/0.05/50 ms gates. Blockers: D1 no development screen / no wall-clock 50 ms; A mixing unresolved; E is diagnostic guidance only. |
| 2026-10-19 | D1 development screen (v1) | Frozen gates **0.25 / 0.05** unchanged. Method: six-node prior-weighted one-shot Laplace (`bounded_knot_summary`). **0/24** pass. Worst mean **3.290**, CDF **0.418**. Wall-clock 16/24 (f16 **158–195 ms**). Artifact: `fusion-bounded-knot-summary-screen-20261019-01.json`. |
| 2026-10-19 | D1-screen v2: ieks_fault | Freeze first: `fusion-bounded-knot-summary-ieks-fault-v1-freeze-20261019-01.json`. Named successor **`bounded_knot_summary_ieks_fault_v1`**: ≤4 Newton steps on mixture Hessian (solve-only ridge), causal supports (no FD trim), six-node×{good,fault} forced-label Laplace about MAP, log-sum-exp weights, one-sided physical FD, `std::async` over nodes. Gates **unchanged**. Rescreen: **0/24** pass, **24/24** complete. Worst mean **3.032**, CDF **0.398**. Wall-clock: f4 ≤3.6 ms, f8 ≤12.6 ms (**16/24** ≤50 ms); f16 **63–68 ms** (0/8) — ~2.5× faster than v1 but still over budget. Best near-miss: h0-f4 mean **0.103** / CDF **0.0515** (CDF gate 0.05). Artifacts: `/var/tmp/hexapod-bounded-knot-summary-ieks-fault-v1-screen-20261019-01/`, `fusion-bounded-knot-summary-ieks-fault-v1-screen-20261019-01.json`. Held-out sealed. |
| 2026-10-19 (blocker) | Hard user decision | Bounded online Laplace/{good,fault} exports remain **~12×** mean-gate and **~8×** CDF-gate from pass after the planned richer-export + cost cut. Exact six-node offline still **24/24** on the same histories. **Do not silently retune 0.25/0.05.** Options for the user: **(A)** keep gates and require a new method class (e.g. lag-local fault enumeration / worker hosting exact-node at non-50ms SLA); **(B)** explicitly redefine product acceptance for approximate online (new predeclared gates + rollout); **(C)** defer online fusion until observability/excitation or physical aiding changes the information content (E report). Keep held-out sealed until A/B/C is chosen. |
| 2026-10-20 | Review of the fast-export blocker | The preceding request for a user decision is superseded: the user authorized continued software batches, and the existing gates remain in force. Review found `physicalCovFromBoundary` uses only kept **innovation** Jacobians although retired innovations still affect current outputs. The v2 weights use peak forced-label likelihood without latent-prior or curvature-volume terms, and its two forced masks omit mixed histories. These are implementation/approximation defects; 0/24 cannot by itself rule out correctly accounted quadratic methods. |
| 2026-10-20 | Complete quadratic export and initialization screens | Independent Gaussian normalizer/output controls pass. Prior-centred corrected export: 12/24 computed, 0/24 accuracy. Good-branch initialization: 6/24 computed, 2/24 accuracy. All failures retained; no invalid node dropped. See §15.1. |
| 2026-10-20 | Shared conditioning tree | Original exact-node proposal retained all 24 passing streams, with CDF differences ≤4.04e-14. Hardest measured repeat 13.68 s vs 21.63 s. Frozen cheap-label alternative: 22/24, rejected as a complete solution. |
| 2026-10-20 | Physical-state recursion | Retired-state projection, clock/process advancement, nonlinear renderer, two-label update and bounded recent-mask closure implemented. First-order and second-order candidates each complete 24/24, pass 18/24 accuracy and 8/24 cold-prefix deadlines. Six-node × 16-history affine controls match exact evidence/moments. See §§15.2–15.4. |
| 2026-10-20 | C2 null-vector repair | One shared null vector replaces row-wise draws; random-state cache invalidation added. Identical-chart identity and complete Gaussian transition controls pass (9,762 cumulative checks). Historical C2 rejection claims corrected; no new C2 accuracy qualification claimed. |

## 15. Correct the fast-export accounting before selecting a new method

The stored process blocks are independent innovations, not physical Markov
states. Taking the Schur marginal of a subset of innovations is valid, but
then applying only that subset's output Jacobian loses the contribution from
the retired innovations. For an affine output `y=b+Jz` and a quadratic posterior
with information `H`, the correct exported covariance is `J H^-1 J'` using the
complete `J`. A future bounded implementation must carry the physical boundary
state or an equivalent joint output/separator marginal before retiring data.

Likewise, peak likelihood is not node evidence. For a quadratic expansion of
the normalized negative log joint density `c+g'd+0.5 d'Hd`, its integral is

```text
log Z_quadratic = -c + 0.5 g'H^-1g + (n/2) log(2*pi) - 0.5 log det H
```

Multiply by the original node prior once. This is exact for a linear Gaussian
model; for nonlinear local mixtures it remains an approximation and requires
development validation. Exporting a Gaussian does not make the true posterior
Gaussian. Numerical damping cannot be included as physical information.

Next bounded diagnostic, frozen before scoring:

- Name: `full_joint_mixture_quadratic_v1`.
- Exact local good/fault sum at every active packet; all six original nodes.
- Up to 12 Armijo Newton iterations, 16 direction attempts and 16 backtracks;
  gradient tolerance `1e-5`; a failed node withholds the whole result.
- Mixture-aware Gauss–Newton curvature, explicitly approximate where renderer
  second derivatives are omitted. Positive undamped information required.
- One factorization per node, reused for the normalizer and complete output
  covariance; no full inverse or separate Schur inverse required.
- Independent linear-Gaussian normalization/output controls, including negative
  controls for dropped retired innovations and equal peaks with unequal volume.
- Freeze actual source/executable/reference hashes, then score the same 24
  development requests with **0.25 / 0.05 / 50 ms unchanged**. Deterministic
  repeats measure timing, not additional statistical replication.
- This diagnostic is a full-batch export repair. It must not be described as
  chronological bounded-memory fusion or open the held-out cohort. Follow its
  result into the next justified batch without asking to change the gates.

### 15.1 Results and continuation — 2026-10-20

The independent Gaussian controls confirm both accounting defects. In the
retired-innovation example, dropping the retired contribution changes output
variance by **1.36036** despite an otherwise correct Schur marginal. Equal
peak likelihoods with different curvature give different integrated node mass.
The corrected helper reuses one undamped factorization for output moments and
the normalizer; its 17 controls pass.

| Frozen diagnostic | Completion | Accuracy | Timing / decision |
| --- | ---: | ---: | --- |
| Full joint mixture quadratic, prior-centred start | 12/24 | 0/24 | All requests finish within 50 ms, including explicit refusals; this is not 24 valid timely estimates. Reject as fusion. |
| Same target, fixed-good-branch initialization | 6/24 | 2/24 | Starting basin improves; remaining approximation/initialization failures persist. Stop this Gaussian-export family. |
| Exact six-node integration, frozen cheap label proposal and shared conditioning tree | 24/24 | 22/24 | All means pass (worst 0.2004); CDF worst 0.07556. Reject as full solution; retain exact shared-tree algebra. |
| Original passing proposal, shared conditioning tree only, **same streams** | 24/24 retained | 24/24 retained | CDF change at most **4.04e-14**; identities/counts/words unchanged. This is algebra retention, not 24 new statistical trials. |

The prior-centred optimizer finds a broad fault basin: h0/f4 gives aggregate
log evidence around **−2.17** after accounting corrections, while the accurate
importance integral gives **16.223**. A fixed-good-branch start can reach the
sharp basin. This explains why more steps at the old start or more covariance
bookkeeping alone cannot solve the remaining distribution error. An initializer
may use a fixed branch while the actual target still sums every local fault
alternative; initialization does not qualify a Gaussian as the full posterior.

The retained shared-tree implementation conditions the common complement once,
then shares the complete four-label binary tree. It preserves the normalized
structured proposal and every target factor. At h1/f16 the repeat is **13.68 s**
versus **21.63 s** originally. Measured phases are **2.39 s preparation**,
**10.22 s integration**, **0.55 s summary** (other work/reporting accounts for
the remainder). These are development-host timings under concurrent tests,
not worker p99 qualification. Preparation caching alone cannot meet 50 ms.

### 15.2 Physical-state retirement building block

`relative_navigation_physical_boundary.hpp` now projects the complete quadratic
onto the latest **six physical knots × 13 state coordinates**. Its size is fixed
by the already-frozen five-interval lag; retired innovations contribute through
the full projection. It retains cross-knot and motion/gyro/height/attitude/bias
covariance, supports singular process noise without inverting it, and rejects
bad identity, dimension, covariance and heading-chart cases. All six calibration
alternatives remain separate. The projection's **2,426 controls pass**, including
retire-then-propagate equivalence with a full Gaussian innovation calculation.
The follow-on affine exposure seam returns both shared-two-axis fault branches
and their integrated predictive masses, rejects duplicate/already-folded IDs,
identity changes and exposure intervals outside the retained states, and checks
zero/one fault-probability limits. It applies a new factor once and performs no
branch compression. Additional controls cover this seam.

This projection alone supplies the missing separator representation. Its output
is a declared quadratic approximation. The continuation in §15.3 adds the
nonlinear process/renderer connection and an approximate recursive mixture;
neither component grants confidence/control authority or qualifies a worker.

The D1 continuation sequence (items 1–5 implemented below as a test-local
candidate; item 6 remains unqualified) is:

1. Connect the checked affine propagation/exposure primitives to the physical
   model's nonlinear renderer and acquisition clock. Advance this physical
   separator with only new independent process noise;
   retain the acquisition knots required by outstanding/overlapping exposures.
2. Admit each new raw exposure exactly once. Freeze identity/frontier handling;
   delayed evidence uses retained states, never reuses already folded evidence.
3. Keep the six normalized node masses and a declared finite representation of
   recent fault alternatives. Calculate predictive normalizers, not peak costs.
4. Validate the entire recursive update against exact affine mixture oracles,
   including retirement, reordering, missing packets, epochs and singular Q.
5. Freeze a new nonlinear approximation contract before scoring. Compare at
   every boundary with the complete batch; keep any 0.25/0.05 failures visible.
6. Measure complete acquisition-to-publication age and queue work. Retire
   history through the physical separator; do not rerun a growing batch and
   call its bounded output size bounded computation.

The held-out set remains sealed. No default, physical sensor, robot or authority
setting changed in this batch. Machine-readable results and source/rebuild
evidence are recorded in
`testing-baselines/hardware/fusion-joint-export-cost-report-2026-10-20-01.json`.

### 15.3 Recursive physical-state candidate — implemented and screened

The continuation implements acquisition-clock prediction, the original nonlinear
exposure renderer, both packet-fault branches, six node masses from cumulative
predictive evidence, and explicit Gaussian moment closure only within a node
and its four most recent raw fault bits. Storage is bounded at six 13-coordinate
physical knots and 16 components per node. No original innovation history is
stored in the live bank. The test driver processes an entire frozen prefix from
cold start; it is not a production worker or a live sensor adapter.

`physical_separator_gaussian_sum_v1` completes **24/24** and passes **18/24**:
f4 **6/8**, f8 **8/8**, f16 **4/8**. The retained misses are h2/f4, h0/f16 and
h1/f16 (each repeated twice). The cold-prefix 50 ms gate passes **8/24**;
f16 wall time is **0.185–0.288 s**. This is progress from the old fast exports,
but it does not pass the accuracy or runtime qualification gates.

An independent affine mixture control checks every one of the **six × 16**
short fault histories: normalized mass, predictive evidence, physical mean,
and full covariance agree with the complete Gaussian batch. The nonlinear
renderer and one-step process also agree with the original trajectory model.
Since h2/f4 fails before any fault-history compression, history retirement or
the recent-mask budget alone cannot explain that miss. Nonlinear update and
distribution-shape effects still need resolution.

### 15.4 Second-order predictive correction — bounded experiment stopped

The literature describes Gaussian second-order predictive moments [R13]:

```text
mean correction_a = 0.5 tr(H_a P)
residual covariance_ab = 0.5 tr(H_a P H_b P)
```

The implementation keeps camera `R` and fault `B` separately and unchanged;
the curvature residual is explicitly statistical-linearization uncertainty in
the approximate update. It uses local derivatives inside the original domain,
not discarded sigma points or a covariance ridge. Independent quadratic-Gaussian
controls verify the mean and covariance, including mixed Hessian terms.

`physical_separator_second_order_v1` again completes **24/24**, with **18/24**
accuracy and **8/24** cold-prefix deadline passes. h2/f4 mean error improves
0.292→0.224, but CDF is still **0.0908**. h1/f16 CDF improves 0.0625→0.0555;
h0/f16 remains **0.1414**. f16 wall time rises to **0.377–0.673 s**. Retain the
math and diagnostics; reject this implementation as the default replacement.
Do not continue a curvature-step or fault-window tuning grid on these histories.

The next accuracy batch should preserve a bounded non-Gaussian representation
of shared nuisance uncertainty, using the affine controls and the nonlinear
f4 no-compression case to isolate the change. Separately expose persistent
per-window admission/publication so runtime is measured at actual cadence;
the recorded cold-prefix gate must remain visible and cannot be relabeled a
pass using an unmeasured per-step estimate. F remains sealed.

### 15.5 Additional C2 correctness repair

The shared-m bridge sampled a fresh normal for every **physical row × null
coordinate**, rather than one null vector reused across all rows. Consequently
its alleged null draw could alter measured coordinates even between identical
charts. It now draws each null coordinate once, and its cache is invalidated
when the random stream advances. An identical-chart identity and random-word
count detect the exact previous defect. A complete Gaussian transition control
checks node masses, means and central CDFs against independent dense evidence.

The previous assertion that node-specific charts forbid keeping numerical `z`
fixed was too strong. Gibbs under the normalized target
`pi(n)*phi(u)*phi(z)*L_n(u,z)` is valid in that parameterization; a shared-m
augmentation is a different valid coupling when implemented correctly.
Different conditional weights alone do not diagnose an incorrect target.
The old test requiring a large difference rewarded the null-draw bug and has
been replaced with the mathematical identity. The repaired contracts pass.
The historical C2 screens stay preserved and are not rescored as successes.
The repaired bridge was rescreened on 2026-10-21 at
`/var/tmp/hexapod-joint-proposal-subspace-chain-repaired-20261021-01/`:
**24/24 complete, 0/24 pass**, worst mean/refSD **6.42**, worst CDF **0.584**.
That screen rejects the repaired sampler under the unchanged 0.25 / 0.05 gates.

- **[R13]** Roth and Gustafsson, [An Efficient Implementation of the Second Order Extended Kalman Filter](https://www.diva-portal.org/smash/get/diva2:511843/FULLTEXT01.pdf), FUSION 2011.
  Second-order Gaussian moment identities and their limits; this does not
  establish posterior accuracy for the present mixture/closure approximation.

### 15.6 Persistent admission, actual publication age and block algebra

Implemented `PhysicalRecursiveSession` as a test-only persistent bank, rather
than rerunning a growing fixture for every output. The session retains at most
six physical knots × 13 coordinates and 16 recent-label components per node.
All six alternatives commit atomically. Duplicate captures, missing sequence
numbers, invalid geometry, non-finite data, stale admission, epoch/calibration
changes and unqualified missingness reject the window and fence publication.
Failed work does not consume evidence or partially advance a node. A valid
subsequent window can recover. No production worker or sensor path is connected.

The publication guard measures raw-evidence age at admission **plus** elapsed
monotonic time through output construction. A missed deadline withholds the
posterior, not just a diagnostic flag. Advancing the numerical bank is distinct
from publishing a usable result; neither grants control/confidence authority.

The optional `--block-algebra` comparison exploits selector rows for retained
states and the new 13-state transition block. It preserves the complete
covariance, process noise, domain checks and PSD validation. Independent dense
prefix comparisons check every component's mass, mean and full covariance.
This is an algebraic implementation change, not a noise/likelihood change.

Final identical-binary development screens, original four histories and two
timing repetitions, are retained in:

- `/var/tmp/hexapod-physical-persistent-20261020-05`
- `/var/tmp/hexapod-physical-persistent-block-20261020-04`

| Screen | Dense | Exact block algebra |
| --- | ---: | ---: |
| Numerical posterior parity with cold replay | 24/24 | 24/24 |
| Original mean/CDF accuracy | 18/24 | 18/24 |
| Timely publications across 112 windows | 76/112 | 96/112 |
| Newly arrived raw-flow windows timely | 76/96 | 96/96 |
| Peak update work | 56.0 ms | 46.5 ms |
| Evidence already over 50 ms old at admission | 8 | 8 |
| Other expired publications | 28 | 8 |

The final eight processing-expired block windows had raw flow **40 ms old**
at admission and exceeded the remaining 10 ms. Eight more had 80/120 ms-old
raw evidence and were ineligible before computation. These missing-data cases
remain visible; no freshness bound was relaxed. This is not proof of sustained
40 ms service cadence, p99, queue stability, live-clock mapping or qualified
availability. The first persistent screen and pre-publication-fence development
screens are retained as superseded diagnostics, not final source evidence.

Contracts also check deliberate publication delays, recovery, both propagation
implementations, and missing/delayed captures. Highest observed host time is
monotone even after rejection: a future stale admission cannot be rolled back
to an earlier host time to make its evidence appear fresh. Machine-readable final screens,
source/rebuild provenance and verification are recorded in
`testing-baselines/hardware/fusion-physical-persistent-report-2026-10-20-01.json`.

### 15.7 Bounded nuisance shape: implemented fixed split, not qualified

The remaining short miss is h2/f4, where no fault histories have been merged;
the failing longer cases also concentrate in height/pitch and their coupled
translation. Exact affine-mixture controls pass. This supports testing a richer
continuous nuisance representation, not changing fault priors or enlarging the
recent-label budget as the sole lever.

The bounded experiment was specified as follows:

1. Add a positive-weight, moment-preserving Gaussian split of shared nuisance
   uncertainty as an **explicit numerical density approximation** [R14]. Start
   with a fixed small rule and a declared geometry-based direction; do not tune
   thresholds against the failing truth CDF or change the original target prior.
2. Preserve cross-covariance and component provenance; never merge nuisance
   cells merely because their four recent fault bits match. Keep all six model
   nodes and every local good/fault alternative, with normalized predictive mass.
3. Test prior mass/mean/full-covariance reconstruction, singular directions,
   nonlinear synthetic cases, domain refusals and affine controls. Record density
   approximation error explicitly: moment preservation is not equality of laws.
4. Freeze the rule and code before the original 24-request development screen.
   First inspect h2/f4 as the no-history-compression isolator; retain all other
   cases and the unchanged 0.25/0.05 gates. Do not silently select a favorable
   nuisance axis or split width after scoring.
5. Reject a split that changes moments, loses an alternative, crosses the domain
   without refusal, or merely trades the same six misses for different ones.
   If it materially improves accuracy, use the persistent interface for bounded
   per-window cost/availability measurement before any worker connection.
6. If splitting remains insufficient, prefer Rao–Blackwellized sampling of the
   nonlinear nuisance block with exact conditional motion/fault calculations,
   using the repaired subspace and affine controls. Computational resampling is
   authorized; dropping model hypotheses or opening F to tune remains forbidden.

The fixed test-local branch is now implemented: a positive GH3 rule represents
half the initial shared-height variance, with a Gaussian residual carrying the
other half. The conditional height direction preserves all cross-covariance;
the mixture preserves moments through degree five. Its standardized sixth
moment is **14.25, not 15**, so it is explicitly **not an exact Gaussian prior
rewrite**. This is an estimator density approximation to the unchanged target,
not permission to substitute that mixture as the declared physical prior.
All six model nodes and both packet-fault alternatives remain. Three nuisance
cell IDs survive closure separately, with a hard cap of 288 components.

Prior moment/covariance reconstruction, singular-height behavior, no cross-cell
merging, dense-prefix parity, admission/freshness guards and both propagation
implementations are tested. The first frozen split screen completes 24/24 but
still passes **18/24**, retaining the same three distinct misses. h2/f4 improves
from mean/CDF 0.292/0.107 to **0.201/0.0765**, still above 0.05. h1/f16 CDF
worsens from 0.0625 to **0.0711**. Peak update work rises to roughly **155 ms**
on the final identical-binary screen, with only **48/112** timely windows.
Stop this fixed split as a replacement: it does not meet the accuracy or runtime
gates. Do not respond with an axis/width tuning grid on the same histories.
The final identical-binary rerun at
`/var/tmp/hexapod-physical-height-split-20261020-02` is retained in the persistent evidence report.
F remains sealed and production remains unchanged.

- **[R14]** Huber, [Adaptive Gaussian Mixture Filter Based on Statistical Linearization](https://arxiv.org/abs/1203.6750).
  Gaussian splitting reduces local linearization spread while preserving mass
  and moments. It remains an approximate density representation with a cost/
  accuracy trade-off; this does not establish accuracy of a proposed split here.

### 15.8 Next direction: conditional nonlinear sampling, exact motion updates

The accounting, affine-mixture, physical-boundary and publication defects now
have dedicated controls. A second-order correction and a fixed richer density
both improve the short nonlinear case without clearing it. The next useful
accuracy branch [R15, R16] is to avoid forcing the shared continuous nuisance posterior
into Gaussian components at all, rather than stacking another local correction.

1. Reuse the original Gaussian initial/process roots and the exact conditional
   motion model. Sample nonlinear gyro/height/attitude uncertainty; condition
   position, velocity and persistent camera bias analytically. Do not replace
   the target prior with the diagnostic split density.
2. Keep six independent computational populations, one for every original
   model node. Estimate each node's predictive normalizer and combine with its
   original prior mass once. Resampling computational particles is authorized;
   removing a model node or changing its prior is not.
3. At each packet, calculate both good/fault predictive masses. Use their sum
   for the incremental evidence and their normalized conditional probabilities
   for a fully adapted computational label draw. No hard residual gate or
   deterministic fault-history deletion. Qualified exogenous missingness adds
   no camera factor; an invalid-domain target point contributes zero target
   mass with explicit diagnostics, never a silently renormalized prior.
4. First verify f4 against all 16 exact fault histories and the complete
   nonlinear development reference, including likelihood normalization and
   repeated-seed MCSE. This isolates the h2/f4 miss before retirement. Freeze
   population size, resampling rule and streams before scoring the full set.
5. Use the physical separator for bounded motion covariance and the persistent
   admission/publication interface. Do not retain a growing innovation vector
   or relabel cold replay cost as a per-window result. Report ESS, ancestor
   concentration, node-weight error and domain mass alongside mean/CDF error.
6. If long histories degenerate, investigate an explicitly target-preserving
   resample/move or conditional-SMC update with an oracle test. Do not invent a
   rejuvenation move that changes retired histories without accounting for the
   boundary density. If budget/accuracy still fails, record that failure rather
   than increasing a hidden computational cap or weakening the gates.

This branch is now implemented and screened; §16 records the complete result,
including rejected computational variants. The exact-node integral remains the
offline comparator. The sampled nonlinear branch is a development runtime
candidate, not a production estimator. Promotion still requires calibrated
uncertainty, meaningful availability and complete acquisition-to-publication
deadline/queue qualification, followed by F.

- **[R15]** Doucet, de Freitas, Murphy and Russell,
  [Rao-Blackwellised Particle Filtering for Dynamic Bayesian Networks](https://www.cs.ubc.ca/~murphyk/Papers/rbpf_uai00.pdf).
  Analytically integrate a tractable conditional block and sample the remainder;
  this reduces sampling dimension, not the need to verify the target or budget.
- **[R16]** Doucet and Johansen,
  [A Tutorial on Particle Filtering and Smoothing](https://www.stats.ox.ac.uk/~doucet/doucet_johansen_tutorialPF.pdf).
  Proposal choice, normalized incremental weights, resampling and path degeneracy
  motivate the next test design. Resampling does not guarantee long-horizon
  diversity or remove the need for independent accuracy/MCSE checks.

## 16. Bounded nonlinear-input sampling with exact conditional motion — 2026-10-20

### 16.1 Implementation and target accounting

Implemented test-local `ConditionalMotionSeparator` and `BoundedNonlinearNode`.
Nonlinear gyro/height/attitude paths are sampled from the **original Gaussian
initial/process law**; position, velocity and persistent camera bias remain
conditionally Gaussian. Initial motion/input cross-covariance is retained by
the existing orthogonal conditional construction. One process-noise draw is
shared by all analytic fault branches of a nonlinear particle, not redrawn per
branch. Invalid-domain target samples have zero mass **with their normalization
cost retained**; there is no truncated-prior substitution or free renormalization.

Each of the six original model nodes has its own computational population.
Its evidence normalizer is estimated and combined with its original prior mass
once. Both good/fault likelihoods enter the predictive increment. Qualified
exogenous missingness adds no camera factor. Computational resampling occurs
within a node; no model alternative is deleted or assigned a new prior.

Keeping the **newest two raw labels analytically unresolved** is the useful
variance reduction. After a third raw packet, conditionally sample the oldest
of the three labels and retain four recent conditional Gaussians (eight
transiently). Proposal probability times the retained conditional distribution
reconstructs the original joint target. This is delayed sampling, **not**
Gaussian moment merging, deterministic fault pruning or a likelihood floor.
There is no unaccounted old-history jitter/resample-move kernel.

### 16.2 Frozen development screens and decisions

Each row was frozen before execution. All use the same four already-open truth
histories at f4/f8/f16 and two numerical streams (24 comparisons). Eight extra
independent streams on h2/missing/f4 diagnose short-case Monte Carlo variation;
they are **not** eight new truths, tail calibration or reference qualification.
Original mean **0.25 SD**, both CDF-limit **0.05**, and **50 ms** gates remain.

| Computational variant | Original accuracy | Extra short diagnostics | Decision |
| --- | ---: | ---: | --- |
| Current-label draw / multinomial resampling | 17/24 | 8/8 | Retain control, not replacement |
| Stratified resampling | 17/24 | 8/8 | Insufficient alone |
| New-label-adapted ancestor selection | 18/24 | 8/8 | Insufficient alone |
| Original-Gaussian initial Latin hypercube | 19/24 | 7/8 | Reject as complete; short diagnostic regresses |
| Defensive auxiliary lookahead with exact C/a correction | 18/24 | 8/8 | Insufficient; not a target change |
| Two analytically pending raw labels; 256 particles/node | 23/24 | 8/8 | Near miss remains red: worst CDF **0.05014070005** |
| Two independent populations of 256 per original node | **24/24** | **8/8** | Keep development candidate; runtime unqualified |

The last row explicitly increases total nonlinear particles from **1,536 to
3,072**. It is a new declared computational budget, not another 256-particle
success or a new model prior. Replica posteriors are pooled using **unnormalized
evidence and original node prior divided by two**. Equal averaging of normalized
replica posteriors is incorrect and has a dedicated unequal-evidence control.

Worst retained mean error is **0.08483040198 reference SD**, and worst CDF
error is **0.03771403247**. This clears the reused development accuracy screen;
it does not establish long-history reliability, posterior coverage, reference
mixing, held-out performance or practical fusion readiness.

### 16.3 Exact bounded-state and runtime work

The first correctness implementation retained six complete motion knots (36
dimensions). Past velocities and duplicate bias copies do not enter future
exposure factors. Exact Gaussian marginalization retains six **position** knots,
current velocity and **one** persistent camera bias: at most **16** dimensions,
with the complete covariance. Dense complete-batch controls cover all six model
nodes, all 16 short fault histories, longer diverse fault masks, drift/missing
inputs and both retirement policies. Means, full covariance and predictive
evidence agree at the existing algebra tolerances.

Additional exact implementation changes:

- Fixed-capacity state and scratch storage, with explicit capacity refusal.
  No per-state covariance/mean heap allocation or silent truncation.
- Reuse only exposure geometry across the analytic branches sharing the exact
  same nonlinear input path. Each branch recalculates its own residual,
  covariance projection and likelihood. Mismatched geometry is refused.
- One owned transactional snapshot per population, committed only when all
  six nodes/replicas finish successfully; no redundant inner deep copy.
- Retirement driven by the **complete declared unconsumed/future capture
  frontier**, not observation values, low weights or expired deadlines. The
  synthetic plan permits two position knots plus velocity/bias at boundaries
  (dimension eight). Pending/late captures must retain their wider separator.
  This is not a live-sensor scheduling assumption.
- Original pivoted PSD validation retained, including tolerances and arithmetic;
  the inline row layout has randomized singular/indefinite/non-finite and
  tolerance-edge equality controls. No covariance clipping or skipped checks.
- Reserved posterior storage and direct output construction avoid large
  repeated allocations. The full mixture, cross-covariance and both CDF limits
  remain represented.

Same-stream full-to-compact controls compare all 32 replays. The compact and
frontier/inline variants retain the pass/fail decisions, weights and genealogy.
The twin-to-frontier/PSD replay records **5,376 checks** and zero differences in
reported means, variances, both CDF limits, node evidence and node weights.
This is arithmetic retention, **not new accuracy trials**. Separate batch
contracts check full covariance, which the per-axis report cannot certify alone.

Initial numerical-window timings on this WSL host:

| Exact implementation variant | Median | Maximum | Windows ≤50 ms |
| --- | ---: | ---: | ---: |
| Two-population baseline | 106.8 ms | 163.9 ms | 25/112 |
| Inline state storage | 82.1 ms | 111.0 ms | 39/112 |
| Complete declared frontier | 70.5 ms | 101.9 ms | 40/112 |
| Frontier + inline PSD/output layout | 74.7 ms | 233.2 ms | 38/112 |
| Fully inline motion/exposure scratch | 80.0 ms | 121.0 ms | 38/112 |
| Persistent admitted session, numerical update only | 67.5 ms | 97.0 ms | 40/112 |

These are sequential development measurements, not a controlled performance
comparison or p99 claim. In particular the last layout change has **not**
established a speed win. They exclude final posterior construction/publication,
so even a timely row would not qualify the acquisition-to-publication deadline.
Profiling identifies covariance audits, Gaussian conditioning and allocation/
copying as major costs. The original 50 ms requirement remains red.

### 16.4 Next authorized implementation batches

1. **Implemented and screened:** finish allocation-free bounded motion/exposure scratch and verify exact
   same-stream retention; compare release builds without fast-math. Record
   complete costs, not only a favorable median. Do not lower particles, drop
   fault branches, alter noise or weaken PSD validation to buy a pass.
2. **Implemented and screened (§16.5):** add a persistent **observation-only** wrapper around this exact sampled bank.
   Admit complete capture plans, monotonic clock/identity and pending-exposure
   frontier explicitly. Commit every population atomically. Account for full
   output construction, raw acquisition age, queue wait and publish-time age.
   Withhold late outputs without erasing the numerical bank or fabricating
   freshness; a later clock rollback cannot revive expired data.
3. Measure a fixed worker schedule/pool and sustained queue pressure. Compare
   identical streams and include handoff/copy/summary costs. Retain bounded
   storage and cancellation/generation fences; no production wiring yet.
4. Run longer-history independent computational streams and genealogy/MCSE
   diagnostics, then independently generated uncertainty-coverage histories.
   These are different from reusing f4/f8/f16; poor diversity must be recorded,
   not covered by a claimed effective particle count. Reference resolution
   remains a separate prerequisite for a definitive accuracy claim.
5. Only after accuracy, availability, coverage and deadlines pass, open sealed
   F once under the frozen promotion rules. Live sensors, control authority and
   production enabling remain separate later decisions.

No production fusion, sensor aiding, safety defaults, hardware or frozen v16
physics fixture changed in this batch. All raw screen/source archives and the
consolidated report are retained under `docs/testing-baselines/hardware/` with
the `fusion-bounded-nonlinear-rbpf-2026-10-20-01` artifact family (individual
filenames include `source`, `evidence` or `report`).

### 16.5 Persistent sampled-bank session and honest publication screen

Implemented `NonlinearRbpfSession`, separate from the older Gaussian session
and from production. Its complete capture-plan admission checks identity,
calibration, sequence/acquisition order, explicit missingness and raw arrival
age. Pending/future capture declarations are **binding** when consumed. A new
declaration cannot forget or alter an already-pending slot. A complete declared
frontier is optional; absent one, the wider separator remains. Unknown required
boundary stamps cause refusal, never fabricated history.

All twelve computational populations are updated in owned snapshots and
committed together. A failure after valid numerical work but before retirement
does not consume RNG draws or evidence. Rejected admission fences old output;
the highest observed host time prevents later rollback from making stale data
fresh again. A deadline miss retains the numerical bank, not a stale publication.
Publication checks raw acquisition age plus elapsed processing/wait/summary
time, and removes an output that expires during its summary. Already-expired
banks skip unnecessary publication construction.

The frozen persistent replay retains **24/24 + 8/8** numerical accuracy and
matches the earlier twin population screen exactly (5,376 retention checks;
means, per-axis variances, both CDF limits, node evidence/weights and genealogy).
Dense cold-prefix contract controls additionally compare complete covariance
and persistent branch states. Numerical score and published-window counts are
reported separately; no cold replay is a source of publishable data.

**Availability result: 0/112 published windows** on the reused 24-comparison
screen. Ninety-six raw arrivals have zero raw age at admission, but update plus
summary does not fit 50 ms. Numerical update median/max are **67.5/97.0 ms**;
largest measured acquisition-to-publication/check age is **148.0 ms**. A separate
diagnostic final summary takes up to **35.4 ms**. This is an honest availability
failure, not an accuracy failure and not a reason to stretch the deadline.
Synthetic per-window host timestamps do not qualify a sustained live queue.

Next remains fixed-worker scheduling, complete-cost profiling and bounded
queue-pressure tests, with exact same-stream controls. An independently
extracted Release build and ASan/UBSan controls verify the frozen source before
further scheduling changes. None of these software tests enables live aiding,
changes a probability law or opens held-out F.

### 16.6 Fixed six-worker output experiment

Completed a further exact execution batch: build each population's output into
disjoint, preallocated ranges using at most six workers. The node/particle/branch
order and final mean/covariance reductions remain identical. Contracts compare
every component's weight, mean and complete covariance against serial output;
all 32 same-stream replays retain identical reported results and genealogy.
Accuracy is still **24/24 + 8/8**; no hidden sample-budget change.

The serial independently extracted `-O3` replay is also numerically identical,
but remains **0/112** published windows. Compiler optimization alone is not the
solution. Parallel output construction reduces the measured diagnostic-summary
median/max to about **19.8/29.7 ms**, versus up to 35.4 ms in the serial screen,
but only **1/112** windows is publishable. Update median/max remain **67.9/94.1
ms**. This is insufficient availability, not practical realtime clearance.
These sequential host measurements are not controlled CPU/performance or p99
qualification. Parallel output remains explicit/test-local; production is unchanged.

The next promising exact representation slice is **compact conditional output**:
each particle's sampled nuisance/gain coordinates have zero conditional
variance, so only its six-dimensional motion covariance needs physical storage.
Keep all 15 means, mixture weights, both CDF limits and the full 15-dimensional
**between-component** covariance. Do not confuse sparsity of a conditional
component with zero shared uncertainty in the overall posterior. Verify this
compact publication against the full-mixture serial oracle before using it in
the persistent wrapper. This may remove large repeated zero-matrix writes and
copies; it is a proposal, not an established speed win.

After that, profile the complete persistent path and test a fixed node-worker
pool plus sustained queue pressure. Do not respond to the remaining timing
failure by pruning model alternatives, moment-merging faults, lowering the
declared sample budget after scoring, weakening PSD checks or extending 50 ms.

### 16.7 Verification and retained evidence

Final focused suite: **67/67 pass**, pattern `relative_navigation_.*contracts`,
excluding `relative_navigation_fault_bound_contracts` as in the preceding
focused campaign runs. This is not a complete-repository verification claim.
The final run takes 91.88 s. New controls cover the conditional separator,
sampled/fault inference, persistent session and retention-report refusal cases.

All three new C++ targets were independently rebuilt from a **106-file archived
source closure**, in both `-O3 -DNDEBUG` Release and ASan/UBSan (`-O1`) modes,
without fast-math. Each build passes **533,704 checks** in total: 142,709
separator, 15,418 sampled-inference and 375,577 persistent-session checks.
Sanitizer validation includes leak detection and stops on the first reported
memory/undefined-behaviour error; no such error was reported. This is not a
thread-sanitizer or realtime performance certificate.

Retained artifacts:

- `docs/testing-baselines/hardware/fusion-bounded-nonlinear-rbpf-source-2026-10-20-01.tar.xz`
- `docs/testing-baselines/hardware/fusion-bounded-nonlinear-rbpf-evidence-2026-10-20-01.tar.xz`
- `docs/testing-baselines/hardware/fusion-bounded-nonlinear-rbpf-report-2026-10-20-01.json`

The source bundle is the final parallel-summary implementation. The evidence
bundle preserves each earlier screen's own source archive/manifest, both frozen
build generations, original stdout/stderr/outcomes, same-stream retention,
profiling and focused test logs, and the recorded documents. This prevents the
current dirty HEAD from being mistaken for any earlier experiment's source.
The reference fixtures are unchanged and identified by their original hashes;
their existing frozen fixture archive is reused, not recaptured.

Current tracker: development accuracy **cleared**; bounded numerical/session
contracts **pass**; practical latency/availability **fail**; sustained worker
queue/long-horizon MCSE/coverage **pending**; reference resolution **unqualified**;
F **sealed**; production confidence/control **unchanged and unqualified**.

## 17. Compact output, fixed scheduling and the actual worker boundary — 2026-10-20

### 17.1 Compact output: exact representation, not reduced uncertainty

Implemented `CompactRbpfPart`/`CompactRbpfPosterior` and a compile-time compact
persistent-session variant. Each component stores all **15 means**, its weight
and the conditional **6×6 motion/bias covariance**. The sampled nuisance/gain
coordinates are conditionally deterministic; their uncertainty remains in the
mixture. The aggregate keeps its **full 15×15 covariance**, including all
between-component cross-covariance. There is no diagonalization, nuisance
freezing, mixture compression or posterior-model change.

Component storage falls from **1,928 to 416 bytes** (about 78% less). Unit
controls reconstruct every full conditional covariance element, compare every
component and full mixture covariance exactly, check nonzero aggregate height/
gain uncertainty, and compare both CDF limits at ordinary values, atoms and
infinite tails. Quantile/invalid-input controls also remain. Original PSD,
domain, prior, fault and sample-budget checks are unchanged.

Frozen compact-output screen: **24/24 original comparisons + 8/8 short
diagnostics**. All 32 have exactly matching means, per-axis variance, both CDF
limits, node evidence/weights and genealogy against the full-output screen
(5,376 retention checks). This is same-stream retention, not new truth data.

On this host the diagnostic summary median/max falls to **6.88/10.55 ms**.
Publishable windows rise from **1/112 to 21/112** in that screen. Numerical
update median/max remain **71.4/125.6 ms**. Keep the compact representation, but
do not mistake the output-storage win for end-to-end deadline qualification.

### 17.2 Fixed node-worker pool and transaction/cancellation controls

Implemented `RbpfNodePool`: at most **six persistent threads**, one coordinator,
one batch of at most **12 populations**, no unbounded task queue. It refuses
nested/concurrent coordinators, catches work-item exceptions, and cooperates
with cancellation between independent model jobs. A cancelled/failed batch
cannot commit a subset of the populations. The compact summary can reuse this
pool; component ordering and moment reduction order remain fixed.

The first implementation copies the complete bank before dispatch. It retains
**24/24 + 8/8**, but update median/max are **83.1/129.3 ms**, with **16/112**
publishable windows: no established speed win. A second exact implementation
copies each population into its own worker-owned slot before work, overlapping
independent copies and computation. It again retains every replay result
exactly, with **24/112** publishable windows, update median/max **77.1/99.1 ms**,
and summary median/max **8.69/13.13 ms**. This is bounded scheduling, not a claim
that six threads beat the existing asynchronous implementation overall.

Pool tests cover one/two/six workers, exactly-once population execution,
exceptions, cancelled and competing coordinators. Session controls compare
every branch after cancelled/retried transactions, proving RNG/evidence are
not consumed by a rejected transaction. The pool remains explicit/test-local.

### 17.3 Actual asynchronous worker integration and pressure tests

Implemented `RbpfWindowProcessor` and the restricted `RbpfObservationWorker`
boundary using the existing generic observation worker. This is synthetic/
prequalified-replay only, not `RobotRuntime`, physical sensor aiding or a
production mode. Two acquisition knots and their complete captures form one
bounded event. Payloads expose all 15 means and full covariance, **not** the
full mixture CDF, confidence certificate or control authority. The processor
retains its compact mixture internally.

The generic worker is the sole publication gate on this path. A numerical
`computed` result is not automatically a publishable view. Original admission
and evidence times account for queue wait, processing, summary and snapshot
age. One overflow input is retained verbatim; a second unretainable item gives
a sticky input-loss fence. There is no coalescing or acquisition-time renewal.
Identity/calibration/epoch mismatch is fenced **at ingress**, so an older
in-flight completion cannot become visible after a new source generation.
Reinitialization is not automatic; a new generation requires a new owner.

Deterministic real-backend controls verify:

- A retained/retried window preserves its original 100 ms age and is stale
  under the unchanged 50 ms rule; all three windows are still processed once.
- Joined-worker numerical state equals direct chronological replay, component
  by component, despite queue pressure.
- Input loss, stop/cancellation and identity/generation changes fence old and
  late results; no source fault resets the prior or silently restarts history.

The real-clock paced screen offers a declared synthetic 64-frame stream at
**40 ms per two-frame window**, through **four queue slots plus one overflow**.
The initial three runs, and three repeated runs after ingress-fence hardening,
all reach input loss after **12 offered windows**, far short of the planned 32.
The post-hardening runs process/commit **6/5 windows** before shutdown, with
four stale completions and maximum processing **92.5–99.7 ms**. Usable snapshots
are **0/1/0**. All queues stay within their explicit capacities and fail closed.

This is a sustained service-rate failure: inference cannot keep up with the
declared cadence on this host. Increasing queue capacity would postpone loss,
not fix freshness. Do not change the 40 ms input cadence, 50 ms deadline or
overflow policy to disguise the failure. These timing repeats reuse one truth
stream; they are not an uncertainty-coverage campaign or an accuracy screen.

### 17.4 Profile-directed exact branch-copy work

A complete sampled-session profile (1K CPU samples, none lost) attributes about
**20.5%** to inline covariance PSD audits, **7.7%** to exposure preparation,
**6.7%** to Gaussian conditioning, **5.8%** to prediction and **4.7%** to oldest-
label selection, with further branch/vector copying. This profile also includes
startup/reference parsing; it is not isolated worker p99 or a whole-host CPU
claim. It nevertheless points to numerical/representation cost, not queue locks.

The next exact copy-elision batch is implemented: reserve the known transient
fault-bank capacity, construct children directly in their owned slots, and
stably compact the selected four branches **in place**. Validate the selected
group count before mutation. Preserve branch order, masks, normalizers, label
draws, domain checks and every PSD audit. The complete replay and independent
build results are recorded in the companion runtime evidence report.

The copy-elision screen retains **24/24 + 8/8**, with exactly matching reported
means, variances, both CDF limits, evidence/weights and genealogy (5,376 checks).
Observed update median/max are **60.5/127.1 ms**, versus **77.1/99.1 ms** before
this change; summary median/max are **8.62/10.07 ms**. Timely publications remain
**24/112**. The lower median is not a tail/deadline pass, and these sequential
measurements do not establish a controlled p99 speedup.

The final paced three-run remesure reaches **13 offered windows** before input
loss (previously 12), with **7/7/6** numerical commits and **1/1/0** usable
snapshots. Maximum processing is **88.2/77.5/85.2 ms**. The frozen generated
input checksum is **90248055059733766** in all three runs; only the monotonic
clock placement/OS execution timing changes. The unchanged service-rate gate
is still red. Do not use a larger queue or renew timestamps as a substitute.
All **24** timely development publications are at the **first window**
(end-frame 2). There is no sustained timely sequence hidden in that count.

### 17.5 Remaining path

Compact output and asynchronous-worker hosting are now implemented; sustainable
realtime fusion is **not** unblocked. Keep every original model node, fault
likelihood, physical bound and accuracy/deadline gate. Do not open F, promote
confidence/control, reset history after loss, or wire this into live aiding.

Continue from measured inference cost rather than another queue wrapper:

1. Retain only exact, verified copy/allocation wins; profile the final kernel
   after them. Separate conditional calculation, covariance validation,
   transaction copy, resampling/label work and output costs.
2. Investigate sharing deterministic process geometry across the four analytic
   branches of a sampled input path, with dense/cold-prefix equality controls.
   Covariance/evidence updates remain branch-specific; no reused likelihood
   or unaccounted process-noise redraw is allowed.
3. If validation/conditioning dominates after exact sharing, specify and test
   an equivalent factor-form conditional-motion kernel against the current
   covariance oracle before any replacement. Retain numerical validity/domain
   guarantees; do not simply skip PSD tests to claim a speed pass.
4. Repeat the unchanged paced worker screen only after a material kernel cost
   reduction. Then run longer-history MCSE, uncertainty coverage and reference
   resolution work. Sealed F and production remain later gates.

### 17.6 Verification and evidence

Focused suite **69/69 pass**, with the same explicit exclusion of
`relative_navigation_fault_bound_contracts`; this is not the complete repo
suite. All **five** new C++ targets independently pass `-O3` Release and
ASan/UBSan builds from a **113-file frozen source closure**, with no fast-math.
The large session check count consists mainly of element-by-element full vs
compact covariance comparisons, not independent statistical histories.
Python syntax and unchanged production fusion/flow-aid hashes are checked.

Retained artifact family:
`docs/testing-baselines/hardware/fusion-rbpf-runtime-{source,evidence,report}-2026-10-20-01`.
The report identifies each frozen numerical/queue screen, original stdout and
stderr, source/binary/fixture hashes, retention controls, profile, test/build
logs and the prospective next batch. Earlier artifacts are not overwritten.

## 18. Prospective same-target delayed-label cost experiment

Frozen before scoring: test **one** analytically pending raw label instead of
two, keeping the same six model nodes, two independent populations of 256 per
node, original Gaussian nuisance prior/process, fault probabilities/noises,
stratified resampling/ESS rule and original 0.25/0.05/50 ms gates. Default
behavior remains two labels; production is untouched.

This is **earlier conditional sampling**, not pruning an explanation. On the
second raw observation, use the marginal conditional probability to sample the
older of two labels and keep both alternatives for the newest label. All
historical good/fault explanations remain in the probability law and sampled
boundary; both predictive likelihoods enter every increment. No zeroing of a
small likelihood, deterministic label decision or moment merge is permitted.
The persistent/transient analytic bank changes from 4/8 to **2/4** components
per particle. The fault/physical target is unchanged; the finite-sample
variance and random-number consumption are different.

1. Verify proposal × retained conditional-bank reconstruction for all four
   two-label histories, invalid-group atomic refusal and the identical-noise
   dense-motion/evidence controls at both lag choices.
2. Freeze the single new computational rule and run the unchanged 24 reused
   development comparisons plus eight short-case streams. Do **not** call this
   an identical-stream retention experiment or new truth data.
3. Reject it as a runtime candidate on any original mean/CDF failure. Do not
   alter a seed, budget, prior, fault law or gate to repair a marginal miss.
4. Only if accuracy passes, run the same real-clock 40 ms paced worker screen
   and inspect full publication age, queue loss and sustained availability.
5. Preserve the accurate two-label candidate and its frozen evidence either
   way. A failed trial returns attention to exact process sharing/factor-form
   computation; it does not justify silent production promotion.

### 18.1 Implementation and frozen screen results

The one-label candidate is implemented behind the explicit test-only
`--one-label-delay` flag. Default node/session/worker construction remains **two
labels**. Algebra controls reconstruct the original joint target using proposal
probability × retained conditional mass for every two-label history. Both
one/two-label variants agree with the dense Gaussian motion/evidence oracle
when label noises coincide. Original group-size/normalization/atomic-refusal
checks remain, with a two/four analytic-component bound for the new choice.

Frozen new-method screen: **24/24 comparisons + 8/8 short diagnostics pass**.
Worst mean error is **0.09150 reference SD**, worst CDF error **0.042085**,
against unchanged **0.25 / 0.05**. This is **not** an identical-sample retention
claim: earlier conditional draws change finite-sample variance, genealogies
and subsequent random-word consumption. It still estimates the same full model.
No physical prior, fault/noise parameter or particle count changed.

Numerical update median/max: **34.0/65.0 ms**. Diagnostic summary median:
**2.83 ms**. **90/112** windows are publishable, across later windows as well as
startup: **90/96** fresh-raw windows meet 50 ms, six are withheld as late, and
all 16 old-raw/gap windows remain withheld. The latest accepted age is 49.73 ms;
there is no deadline stretch or timestamp renewal.

### 18.2 Actual worker: service-rate improvement, age still fails

The same explicit candidate is tested through the existing asynchronous adapter,
with the same generated truth/input checksum **90248055059733766**, six worker
threads, four queue slots/one overflow, 40 ms cadence and 50 ms age guard.
All three runs offer/process/commit **32/32 windows**, with **zero overload,
retry or lost input**, peak queue depth **one**, and no terminal source fault.
The two-label baseline overflowed after 13 offered windows. This clears that
short service-rate screen, not long-duration realtime qualification.

Remaining failures are explicit: **15/23/18 stale completions**, maximum
processing **50.4/51.3/47.1 ms**, and only **2/4/1** usable snapshots when sampled
at input-offer times. Queue waiting plus near-period service costs still make
many otherwise-finite results too old. A computed result is never treated as
fresh merely because no input was lost. The observation sampler is sparse;
these snapshot counts are not a continuous-time availability estimate.

Keep this as the promising **opt-in development candidate**, not a promoted
default. Next exact runtime slice: shared process geometry and remaining
state/covariance-copy work, then repeat full-age measurements with more timing
margin. Longer-history MCSE, coverage, reference resolution and sealed F remain
required. Do not weaken 50 ms, skip numerical validity checks or use loss-free
queue completion alone as the definition of unblocked fusion.

### 18.3 Independent build and remaining timing margin

All **69 focused contracts pass** after the sampling experiment. All five
targets independently pass Release and ASan/UBSan builds from the frozen
113-file source closure. Worker queue/age/direct-replay controls exercise both
label budgets. Default two-label construction and production hashes remain
unchanged. No fast-math or validity-check relaxation is used.

The independently rebuilt `-O3` implementation is **identical numerically**
to the tests-preset implementation on all 32 same-method replays (5,376 retention
checks, zero differences). It retains **24/24 + 8/8** and publishes **96/112**
windows: **all 96 fresh-raw windows** meet 50 ms, while all 16 old-raw/gap
windows remain withheld. Update median/max are **35.2/47.1 ms** in that replay.
These are sequential host measurements, not a controlled compiler-speed or
p99 result.

All three optimized paced runs commit **32/32**, with zero input loss. Stale
completion counts improve to **0/5/7**, maximum processing **45.3/45.6/49.9 ms**,
and usable input-time snapshots **25/18/11**. One run clears the short age
screen; the other two do not. This supports keeping the candidate, not declaring
deadline/availability qualified. The remaining queue-wait margin is measurable
and small; repeatability and longer-runtime/coverage work remain required.

Retained artifacts:
`docs/testing-baselines/hardware/fusion-rbpf-one-label-{source,evidence,report}-2026-10-20-01`.
These identify the prospective single method trial, its original-model algebra
controls, both compiler replays, the actual queue runs, source/binary/input
hashes and all independent build/test logs. Earlier two-label artifacts remain
available; the new algorithm is not silently substituted into their scores.

## 19. Prospective exact particle-record compaction

Each nonlinear particle currently embeds a complete representative motion
state **and** owns its analytic fault bank. In delayed-label modes the former
duplicates the first branch after each update/prediction/retirement. Replace
that cache with a direct bank accessor. Legacy single-label particles may own
one motion state separately; delayed-label particles must not allocate or copy
an unused singleton. Standard value-owned vectors retain independent snapshots
and resampling offspring; no shared mutable Gaussian state is introduced.

This is an exact representation change at fixed one/two-label algorithm and
particle budget. Compare all means, variances, CDF limits, evidence and
genealogies against the same-method frozen replay; retain full branch/queue
state equality controls. Keep the default two-label behavior and production
unchanged. Only after exact retention passes should timing/queue screens be
repeated. Do not count these as new accuracy histories or a new inference model.

### 19.1 Exact retention and first real-clock screen

The analytic bank is now the single source of truth. Legacy sampled-label
particles own one separate state, while delayed-label particles own no unused
singleton. Copy/offspring controls verify independent Gaussian ownership.
Both one-label and default two-label methods pass **24/24 + 8/8** and their
same-method comparisons each pass **5,376 checks with zero differences** in
means, variances, CDF limits, evidence, node weights and genealogy. No sampling
algorithm or physical law changed in this batch.

The one-label tests-preset screen has **31.7/58.7 ms** median/max numerical
updates and **92/112** publishable windows (92/96 fresh, 16 old/gap withheld).
The separate paced runs process/commit **32/32** each with zero input loss and
**zero stale completions in all three**. Peak processing is **41.0/42.7/46.1 ms**;
usable snapshots at input offers are **29/29/27**. These short execution repeats
are not independent truth histories, continuous-time availability, a p99 bound,
or deadline qualification. Independent builds and longer service tests follow.

### 19.2 Independent verification and repeatability limit

All **69 focused contracts** pass (the recorded fault-bound exclusion remains).
All five targets pass independent Release and ASan/UBSan builds from the frozen
113-file closure. The rebuilt one-label replay passes **24/24 + 8/8**, matches
the tests-preset implementation on all **5,376 retention checks**, and has
**28.3/55.6 ms** median/max updates with **94/112** timely windows. These host
measurements are not a controlled compiler comparison.

Optimized paced repeats commit all **32/32** inputs with zero loss, but actual
stale counts are **0/12/0**, with processing maxima **42.1/66.4/40.1 ms**. The
middle outlier is retained; the earlier three clean repeats do not establish
repeatable deadlines. Keep the exact storage change, retain the earlier
one-label inference choice as explicit/test-local, and proceed to §20 timing
distribution and history diagnostics rather than changing the deadline.

Artifacts:
`docs/testing-baselines/hardware/fusion-rbpf-particle-record-{source,evidence,report}-2026-10-20-01`.

## 20. Prospective sustained-service and history diagnostics

After §19 independent validation, extend only the test-local worker bench to
fixed **256-window / 10.24-second** captures, at the unchanged 40 ms cadence,
50 ms age guard, queue four/overflow one, six workers, two populations of 256
per original model node, and explicit one-label delay. Three execution repeats
use the same already-open synthetic generator and truth seed. No live sensors,
held-out F, production integration, queue enlargement or deadline change.

Record every processor return's original acquisition age, processing duration
and age eligibility, plus the core worker's authoritative aggregate stale and
publication counters—not just the previous maximum and sparse offer-time
snapshots. Return eligibility is a lower-bound timing diagnostic, not the
later publication decision. Report timing quantiles as sample diagnostics, not probabilistic
worst-case bounds. Any overload, stale result or model refusal remains visible;
do not silently restart the filter or renew timestamps. Record terminal
genealogy/ESS/evidence and full posterior finite/PSD status after joining, so
longer execution cannot conceal weight collapse behind timely publication.

This is a service/history diagnostic, **not** an accuracy/reference or coverage
pass at 512 frames. Longer-history independent computational repeats and a
resolved reference remain a separate next gate. Keep two-label construction
default and all confidence/control flags false. If sustained timing fails,
use the observed phase/age distribution to select the next exact runtime
optimization; do not reduce particles or change the model to make timing green.

### 20.1 First sustained diagnostic (not a controlled timing cohort)

The new target records actual core counters, individual return-time diagnostics
and joined posterior/population health without changing the production worker.
Two initial 256-window runs complete all inputs; actual stale counts are **3**
and **71**. A third offers 93 and loses one input, correctly fences, and stops
with 86 commits. All terminal posteriors remain finite/PSD; no model refusal.
Median processing is **33.4/36.2/41.6 ms**. Queue waiting is distinguishable from
service cost and is the reason a sub-50-ms service maximum can still be stale.

This cohort overlapped evidence compression by this development session
(including the third run). Preserve all outcomes, but **do not attribute its
timing or overload exclusively to the estimator**. Run a separately identified
three-repeat optimized cohort without concurrent build/archive work. It is not
a replacement accuracy trial or permission to discard the loaded failures.

At 10.24 seconds the first completed run has only **1–3 initial ancestors** per
population, despite current ESS often near 256 after resampling. This is a
long-history Monte Carlo warning, not proof that the posterior should remain
broad or that full-model explanations were deleted. Current ESS does not
measure retained history diversity. Independent long-history computational
repeats and a sufficiently resolved reference are needed before claiming
uncertainty accuracy; timely moments alone cannot unblock fusion.

### 20.2 Optimized sustained cohort and verification

All **70 focused contracts** pass. All six targets pass independent Release
and ASan/UBSan builds from the frozen 115-file closure, without fast-math.
The new sustained report helper's no-argument test does not claim realtime
qualification; actual model/queue behavior remains covered by the worker tests.

Three optimized runs, with no concurrent build/archive work from this session,
each commit **256/256**, with **zero overload/loss/refusal** and finite/PSD final
posteriors. Their terminal means and complete covariances are **identical**.
Actual stale counts remain **27/0/21**. Processing medians are
**32.4/30.4/34.0 ms**, sample p99 **58.4/43.3/49.1 ms**, and maxima
**86.9/46.3/59.7 ms**. Return-age maxima, including queue wait, are
**169.1/46.5/96.2 ms**. Usable snapshots at offers: **214/247/192 of 256**.
These are sample timing statistics, not latency bounds or continuous-time
availability. The all-timely middle run does not erase the other failures.

The storage record is now **72 bytes**, excluding its value-owned bank storage;
this is not a claim that each complete particle occupies only 72 bytes.
The numerical law/defaults/production remain unchanged. Keep the implementation
and diagnostics, leave deadline qualification red, and proceed to §21 before
interpreting long-horizon uncertainty or promoting an estimator.

Artifacts:
`docs/testing-baselines/hardware/fusion-rbpf-sustained-{source,evidence,report}-2026-10-20-01`.

## 21. Prospective long-history computational-repeat screen

After the sustained service batch, use the same original synthetic law with
**eight independent computational streams** on the already-open truth seed
771263, separately for stochastic drift and drift/missing regimes. Record
checkpoints **f4/f16/f64/f128/f512**, with fixed 3,072 particles and explicit
one-label delay. The missing-data generator's established gap at frames 7–12
is retained; do not describe this as a new long outage scenario. This opens no
held-out F, changes no physical prior, and grants no publication/control status.

Run admission chronologically without wall-clock sleeps and report it as
numerical history diagnostics, **not** a real-time worker measurement. At every
checkpoint retain all 15 means, full covariance, both truth-CDF limits, node
evidence/weights, ESS, original ancestors and largest ancestor mass. Across
independent computational streams report between-stream SD and mean MCSE,
including ratios to the estimated posterior SD where defined. Preserve atoms
and undefined/singular cases rather than adding covariance jitter.

Computational repetitions of a truth are not independent coverage histories.
There is no resolved f512 reference in this batch: MCSE/self-consistency cannot
certify bias, tails or physical uncertainty. Use the result to decide whether
the next batch should resolve the long reference, add a correctly weighted
path/parameter rejuvenation proposal, or continue exact runtime work. Do not
silently redraw the prior, perturb samples without a target-preserving
acceptance law, or change fixed particle/gate budgets to hide path collapse.

### 21.1 Completed numerical repeat screen and exact gain-weight audit

All **16/16** runs commit **256/256** windows without numerical refusal or
restart. At f512 the between-stream mean SD / average posterior SD reaches
**0.828** (drift, px) and **1.071** (missing, gain_y). Worst inclusive truth-CDF
between-stream SD is **0.260/0.307** respectively. At f16 those CDF SD maxima
were **0.036/0.054**. These are computational variability measurements, not
reference errors, coverage scores or permission to relax 0.05.

The f512 drift CDF range reaches **0.860** on px; gain_y range is **0.722**.
Mean MCSE divides the reported SD by sqrt(8); combining these runs is not a
bounded online solution or a sufficiently resolved reference. At least one
population has one original ancestor in both profiles. Ordinary current ESS
can remain near 256 immediately after resampling and is not a history-quality
certificate.

A separate exact reconstruction uses the original six discrete gain values
and the captured evidence-weighted node probabilities. It reproduces every
recorded gain mean, variance and strict/inclusive truth-CDF limit to
**1.39e-13** (640 checks across all runs/checkpoints). Therefore **all measured
gain-marginal variability is model-evidence-weight variability**, not a noisy
continuous gain update or a CDF export bug. This does not attribute the motion
variability or establish which model weights the true posterior should have.
The audit retains the original weights; it does not substitute equal averaging.

Keep the implementation as diagnostic/test-local, with reference, uncertainty
and runtime qualification still open. The next evidence-directed experiment is
§22 rather than another deadline-only optimization or arbitrary particle jitter.

### 21.2 Verification and retained evidence

All **71 focused contracts** pass; all seven targets independently pass
Release and ASan/UBSan builds from the frozen 117-file closure. The history
run is numerical, not a realtime measurement (independent build/test work
overlapped it). Neither its elapsed time nor its absence of numerical refusals
qualifies the observation worker's deadlines.

Source, raw outputs, stream/input hashes, dispersion, exact gain-weight audit
and build/test logs are retained as
`docs/testing-baselines/hardware/fusion-rbpf-history-{source,evidence,report}-2026-10-20-01`.
F stays sealed; production remains unchanged.

## 22. Prospective common-model-stream variance experiment

The original six alternatives currently use unrelated computational streams
when estimating their evidence. Test an explicit **common-start-stream**
coupling across those alternatives, retaining two independent populations per
model, 256 particles each, the original Gaussian/fault laws, one-label sampling,
individual ESS rules and all existing gates. This changes the **joint Monte
Carlo coupling**, not any model's marginal simulation law. Defaults remain
independent/two-label, and the experiment stays outside production.

Motivation: [Sen, Thiery and Jasra, On Coupling Particle Filter Trajectories](https://arxiv.org/abs/1606.01016)
studies coupling for comparisons of particle-filter estimates. [Deligiannidis,
Doucet and Pitt](https://arxiv.org/abs/1511.04992) use correlated likelihood
estimates in a different, pseudo-marginal MCMC setting. These support testing
variance of **evidence differences**, not a guarantee for this implementation;
the proposed pilot is not their MCMC algorithm or a convergence certificate.

Implementation/decision sequence:

1. Add an explicit test-only common-model-stream flag, default off. The two
   replicas remain independent; all six models share the same initial stream
   within a replica. No synchronization/change of resampling decisions yet.
2. Prove marginal identity: each coupled model population must exactly match
   an independently run control with the algebraically corresponding seed,
   including evidence, branch state, weights and genealogy at fixed labels.
3. Freeze one new-method 24+8 development screen before execution. Do not
   demand same samples as the old independent-method report. If any unchanged
   mean/CDF gate fails, reject this pilot without a long-history campaign.
4. Only if that screen passes, run the predeclared §21 streams/horizons and
   compare all functional/evidence dispersions. Require worst long-history CDF
   dispersion to improve in **both** profiles to retain it as promising; any
   improvement is still not reference, coverage or deadline qualification.
5. If common starts lose useful correlation after adaptive resampling, report
   that limitation. Stage-indexed streams or a target-preserving rejuvenation
   proposal require their own prospective batch, not seed hunting within this
   one. Keep the fixed particle budget and full six-model evidence weighting.

### 22.1 Common-start implementation and short screen

The explicit session/runner `--coupled-model-streams` flag is implemented,
default off. Both one/two-label controls compare every model/replica with its
own algebraically seed-matched independent run. Full branch Gaussian/input
path, masses, ancestry, evidence and resampling accounting are identical;
the replicas remain independently seeded. No resampling schedule or noise law
changes. Existing default construction still selects independent streams.

The prospectively frozen new-method screen passes **24/24 + 8/8**. Worst mean
error is **0.1453 reference SD** and worst CDF error **0.04910**, against the
unchanged 0.25/0.05. The worst short CDF error is higher than the independent
one-label result; a pass is not universal improvement. Proceed only to the
predeclared long-history dispersion comparison. This is not same-stream
retention against the previous sampling coupling or a new truth cohort.

### 22.2 Long-history result: reject common starts as the solution

All **16/16** coupled runs commit all 256 windows. On the identical truth/input
checksums and computational stream list, worst long-history CDF SD rises from
**0.2597 to 0.3115** (drift) and **0.3067 to 0.3595** (missing). Both strict
and inclusive CDF limits are included in this comparison. The predeclared
retain-as-promising condition fails in **both** profiles. Reject this pilot as
the solution; do not use the short 24+8 pass to promote it. Keep the explicit
flag solely for reproducibility/diagnostics, not the production worker.

This result does not prove model coupling cannot help. A common initial seed
is weak coupling: adaptive resampling and invalid-domain paths can consume
different numbers of random words, and particle genealogies can cease to
align. Those are plausible mechanisms, not established attribution of all
observed error. The original independent/two-label default is unchanged; a
full 32-request default replay retains all outputs/evidence/genealogy exactly
(5,376 checks), in addition to the seed-matched marginal controls.

## 23. Next bounded implementation: persistent computational coupling

Do not hunt for a favorable initial seed. The next controlled experiment is
**stage- and particle-indexed random substreams**, then (only if needed)
marginal-preserving coupled resampling. These change computational correlation,
not the physical model or any likelihood/prior/gate.

1. Give initialization, process innovations, resampling uniforms and retired
   label draws distinct deterministic keys containing replica, logical event,
   stage and particle index. Share those keys across the original six models,
   but keep replicas independent. A skipped resample/zero-domain particle must
   not shift every later process/label draw in another model. Declare and hash
   the complete stream recipe before scoring; no time-based seeds.
2. Add small finite-model proposal × target controls, Gaussian/noise-law
   checks and exact per-model comparison with an independently seed-matched
   indexed-stream control. Keep transaction counters in the owned snapshot so
   refusal/cancellation consumes no committed random state. Verify ordinary
   independent/default replay remains identical.
3. Freeze a single 24+8 screen at the same budget, then the same 16 long-history
   runs only if that screen passes. Retain every functional/evidence outcome;
   use the same §22 long-dispersion decision, without interpreting self-agreement
   as reference accuracy. Do not change ESS thresholds or synchronize schedules
   as an unrecorded second lever.
4. If indexing alone is insufficient, predeclare a separate coupled-resampling
   method with correct **individual marginals**, persistent deterministic state
   ordering and tests on arbitrary unequal weights/duplicates/zero masses.
   Common uniforms are not themselves proof of useful state coupling. Account
   for sorting/transport cost in the eventual deadline screen.
5. If neither coupling retains the short gates and improves long dispersion,
   stop that branch. The next alternatives are a resolved long reference and
   an explicitly target-preserving path/parameter rejuvenation pilot—not prior
   jitter, equal model averaging, covariance inflation to hide Monte Carlo
   noise, a lower particle budget or a production authority change.

### 23.1 Indexed-substream implementation and stopping decision

The explicit `--indexed-random-substreams` pilot is implemented for the
test-only fault-bank session. It requires model coupling in the development
runner; defaults remain off. The versioned recipe hashes replica/model base,
stage (initial/process/resampling/retired label), logical event and particle
through the existing SplitMix generator, retaining the original Box–Muller
and open-uniform transforms. Resampling-call counters advance even if ESS
skips a resample; particle-indexed draws avoid shifts from inactive particles.
Counters/state live inside the transactional copy and are not committed on
refusal/cancellation. No ESS, Gaussian covariance, fault likelihood, model or
particle count is changed.

New controls check the declared small address grid and show unrelated draws
cannot advance an addressed process innovation. Both label budgets and stream
recipes exactly match each model's seed-matched independent control (including
full conditional banks/input paths/evidence/genealogy). These are implementation
controls, not a proof of statistical independence or convergence of the PRNG.

The frozen short screen completes all requests but is **23/24 + 8/8**. The
failure is **h1-drift-f16-r0**, CDF difference **0.065435** vs unchanged **0.05**;
its mean error is **0.15685 reference SD** vs 0.25. Stop before the long-history
campaign and **reject this recipe as a solution**. No seed/threshold retuning,
long-run cherry-picking or automatic fallback is allowed. This single failure
does not prove the entire indexed/coupled method class impossible; the frozen
reference itself remains unqualified. It does mean this implementation cannot
be promoted under the written gates.

The remaining software directions are now specifically: independently resolve
long-horizon per-model evidence/current functionals, and design a separately
declared marginal-preserving coupled-resampling or target-preserving
rejuvenation experiment. Do not call efficient queue processing “fusion
unblocked”: model-weight Monte Carlo variability and deadline tails are both
still open. Keep F sealed and production unchanged.

### 23.2 Independent verification and preserved defaults

All **71 focused contracts** pass. All seven targets pass independent Release
and ASan/UBSan builds from the frozen 117-file closure. A new 32-request
ordinary default replay passes **24/24 + 8/8** and all **5,376** same-stream
retention checks with zero numerical differences. These safety/default checks
do not turn the rejected indexed candidate's 23/24 into a pass.

Source, failed screen, default retention and build/test logs are retained as
`docs/testing-baselines/hardware/fusion-rbpf-indexed-{source,evidence,report}-2026-10-20-01`.

## Offline evidence-resolution side study — precision pilot completed

Before designing another particle move, quantify reference/computational error
on the specific disputed **h1-drift-f16** source. It is already open development
data; do not touch frozen inputs, the v16 physics fixture or held-out F.

Use **32 newly declared independent computational streams**, split into two
disjoint groups of 16. Each uses the existing original-law, independent-model,
two-label 3,072-particle method. This is deliberately **offline extra reference
work**, not a runtime candidate or reduction of the fixed online budget.
Expose each population's original log prior and the complete joint evidence
normalizer in the test report so pooling is inspectable and unambiguous.

Pool each stream's function numerator with its **unnormalized evidence** before
normalizing. Never equally average normalized posteriors. Retain per-model
weights, means/variances and both truth-CDF limits. Report contribution weights,
evidence-weight ESS/max contribution, and ordinary delta-method ratio MCSE.
That MCSE is a finite-sample diagnostic, not a rigorous error/convergence bound.

Predeclare precision diagnostics at one tenth of existing score budgets:
mean MCSE ≤ **0.025 frozen-reference SD**, both CDF MCSE ≤ **0.005**; also compare
the two 16-stream groups using the unchanged 0.25/0.05 differences. Undefined
zero-scale cases stay undefined unless their estimated functional is exactly
constant. These stricter reference diagnostics neither change the original
candidate gates nor grant qualification if they pass.

Compare the new pool with the frozen reference and indexed failed result,
without rewriting either old score. The old reference still has
`mixing_qualified=false`. Even a stable pool is not an independent-method
convergence proof. If precision is insufficient, retain that failure and use it
to choose evidence/reference sampling work rather than declare the candidate
or model class solved. Production and all authority/default flags stay off.

### Precision result and scope after the newer §§24–26 work

This side study uses a **separately extracted, previously verified §23
baseline**, with only report metadata added, so it neither overwrites nor
combines the newer coupled-resampling/rejuvenation/eight-replica changes.
It is short-reference work, not another attempt to buy runtime replicas at
f512. All 32 runs complete. Evidence contributions are well balanced:
ESS diagnostic **31.978/32**, maximum contribution **0.03281**. Worst mean
MCSE is **0.00536 frozen-reference SD**; worst CDF MCSE **0.00304**. Both
predeclared precision diagnostics pass, as does the disjoint 16/16 group check.

The pool differs from the frozen reference by up to **0.03435 CDF**. The
previous indexed result differs from this pool by at most **0.03658 CDF**,
versus **0.06543** against the frozen source. This is a **reference-sensitive
miss**, not a retrospective pass: related RBPF calculations can share bias,
and the source still has `mixing_qualified=false`. Keep every old gate decision.

Next independent-method check, fixed before execution: **two** new computational
roots, each **four chains × 4,096 draws after 1,024 warmup**, same frozen h1
truth/inputs, original collapsed-temperature target, original 16-temperature
ladder and cold marginal-slice/grouped-label kernel. Rebuild from an isolated
model snapshot, run its exact/temperature/context contracts, validate every
retained trace, and compare all 15 means and both CDF limits with the source
and evidence pool. No ladder, target, physical gate or seed retuning. This
does not reopen F, qualify the long horizon, or promote a rejected recipe.

### Exact move-kernel review control

A new 32-state enumerated oracle verifies proposal × predictive-normalizer
accounting, full detailed balance, both local/global target invariance, and a
deliberately wrong raw-likelihood acceptance rule. It demonstrates two points:

- A genuinely invariant transition can preserve an **unequally weighted**
  target cloud; equal weights are not a general theorem-level requirement.
  The production experiment's equal-weight restriction is a conservative
  implementation scope, not proof of the Hastings ratio.
- A local kernel can be target-invariant yet reducible. It cannot restore a
  missing old boundary value, even after 100 moves and fresh path identifiers.
  The implemented window move only revisits the newest two knots from its
  stored boundary; it does not redraw the original nuisance/parameter history.

These controls do not prove the continuous rejuvenation kernel correct or
incorrect. They constrain the next full-target move and prevent ancestry/ESS
metadata from substituting for numerical accuracy. See
[Del Moral, Doucet and Jasra, SMC samplers](https://www.stats.ox.ac.uk/~doucet/delmoral_doucet_jasra_sequentialmontecarlosamplersJRSSB.pdf)
for weighted particle/MCMC-kernel accounting. No experimental move is enabled.

## 24. Independent long-horizon evidence resolution, then coupled resampling

The frozen §21 archive already stores every node's log-evidence, normalized
weight, ESS and ancestor count. Resolving those fields across the eight
computational streams, without a new sampler, shows the long-horizon failure
is model-weight instability together with ancestor collapse. Current ESS stays
high and is not a history certificate.

| Profile | f512 worst model weight | Between-stream SD | Range | Replica-mean log-evidence SD | Min original ancestors |
| --- | --- | ---: | ---: | ---: | ---: |
| Drift | model 4, mean 0.609 | **0.260** | 0.220–0.942 | **1.081** | 1 |
| Missing | model 4, mean 0.491 | **0.307** | 0.100–0.904 | **1.169** | 1 |

At f4 the same model-weight SD is about **0.008**. CDF between-stream SD grows
on the same horizon (0.260/0.307 at f512, as already reported). This uses the
existing twelve populations (six models × two replicas); it does not add
particles, retune gates, or treat the dispersion as a reference error. Source:
`docs/testing-baselines/hardware/fusion-rbpf-history-evidence-2026-10-20-01`.

### 24.1 Separately declared coupled-resampling trial

Because common starts and indexed substreams are both rejected, the next
method is **not** another seed recipe on top of them. `--coupled-resampling`
is test-only and default off. It refuses combination with
`--coupled-model-streams` or `--indexed-random-substreams`.

Each replica shares one stratified resampling-uniform sequence, keyed by the
session stream, replica, logical resampling event and particle through the
existing SplitMix generator. A skipped resample still advances the event
counter and does not consume the process generator. Process noise and retired
label draws keep the original per-model seeds. Each model therefore resamples
from its own weights. Common uniforms are a coupling of ancestor indices, not
proof that the particle states stay aligned, and not equal model averaging.

Contracts cover unequal weights, duplicate masses, zero mass, non-finite and
closed uniforms, event alignment across all twelve populations, and exact
equality of one model with a standalone node that uses the same process seed
and the shared resampling base. The other eleven populations are present in
the session, so that equality is the individual-marginal check.

Do not run the §21 long-history list for this method until a frozen 24+8
development screen passes the unchanged 0.25/0.05 gates. A pass still would
not qualify coverage, deadlines or production. If that screen fails, reject
this recipe before the long campaign, as with §23.1.

### 24.2 Short screen passed; long dispersion improved; still unresolved

The frozen screen
(`fusion-rbpf-coupled-resampling-screen-2026-10-20-01`, one-label delay,
compact output, six node workers) passes **24/24 + 8/8**. Worst mean error
is **0.09807 reference SD** and worst CDF error **0.04230**, against 0.25/0.05.
The indexed-recipe miss at `h1-drift-f16-r0` is not repeated (CDF **0.03590**).

The same one-label §21 stream list then commits **16/16**. Worst long-history
CDF SD falls from **0.2597 to 0.2234** (drift) and **0.3067 to 0.2853**
(missing). Both profiles improve, so the predeclared §22 rule **retains this
coupling as promising**. It does not resolve the evidence problem: f512 worst
model-weight SD is still **0.206** (drift) and **0.285** (missing), and at
least one population still has a single original ancestor. ESS is not used as
a pass. This is not a reference, coverage, deadline, held-out or production
result.

Decision record:
`docs/testing-baselines/hardware/fusion-rbpf-coupled-resampling-decision-2026-10-20-01.json`.
Raw screen and history outputs are the matching `.tar.xz` archives beside it.

Next bounded experiment: a separately declared **target-preserving**
path/parameter rejuvenation pilot. Do not add another resampling-uniform
recipe, equal model averaging, prior jitter, or a gate change on top of this
promising but unresolved result.

### 24.3 Can this coupling be improved until it qualifies?

No. Not by tightening the current shared-uniform recipe. The f512 gain is
real and too small for the stability the accuracy gate requires, and the
mechanism is already saturated.

What the flag actually couples is the stratified **index** draw. Process
noise and retired labels stay on independent per-model seeds, and each model
still resamples its own weights. After the particle states diverge, the same
uniform no longer selects comparable physical ancestors. That is why common
starts (§22) and fully indexed streams (§23) were the stronger couplings, and
why both were already rejected: common starts increased f512 CDF SD, and
indexed streams missed the short CDF gate.

Measured against the independent one-label histories, not against a looser
reading of "improved":

| f512 quantity | Independent | Coupled resampling |
| --- | ---: | ---: |
| Drift worst CDF SD | 0.260 | **0.223** |
| Missing worst CDF SD | 0.307 | **0.285** |
| Drift motion-axis CDF SD | 0.253 | 0.223 |
| Missing motion-axis CDF SD | 0.169 | **0.216** (worse) |
| Drift mean pairwise log-evidence-difference SD | 2.95 | **1.60** |
| Missing mean pairwise log-evidence-difference SD | 1.83 | **1.94** (worse) |
| Minimum original ancestors | 1 | 1 |
| Maximum ancestor mass | 1 | 1 |

At f64 and f128 the missing profile's weight SD and CDF SD are also worse
under coupling than under independent streams. The literature target, lower
variance of **evidence differences**, appears only in the drift profile and
still leaves log-evidence differences of order **1 nat**. A 1 nat swing
moves a model weight by a factor of about *e*, which is the 0.17–0.98 weight
range already reported. Current ESS near 230 does not contradict that: ESS
is recomputed after resampling and does not count distinct histories.

Qualification is not "CDF SD went down." The unchanged accuracy gate is
**0.05**. The coupled estimator's own repeated truth-CDF still scatters by
**0.22–0.29**, four to six times that gate, so a long-horizon screen cannot
honestly pass 0.05 until the runs agree with each other more tightly than
the gate. Closing 0.223 down to 0.05 would require about six times the
drift improvement this flag produced (0.037). The missing-profile motion
scatter moved the wrong way. §26 shows the same heavy-tailed evidence:
four times as many independent replicas missed a predeclared halving of the
weight SD. More copies of a collapsed filter do not buy the missing factor.

Further shared uniforms, ESS retunes, or stacking the rejected rejuvenation
move do not establish qualification from these results. A qualifying method
must resolve the scored posterior/evidence functionals, not merely increase
an ancestry counter. Lost old support is a warning for this filter, but an
original ancestor tag is neither a necessary nor sufficient general criterion:
a correct global move can explore new histories without changing that tag.
The current local two-knot move does not restore older boundary support.
A new method still must clear the unchanged short gate before any long claim.

## 25. Prior-proposal path rejuvenation — rejected before long history

`--path-rejuvenation` is test-only and default off. It is refused together
with indexed streams or coupled resampling. Once per two-packet window, each
finite particle may replace its input path by one Metropolis–Hastings
proposal drawn from the original process prior. The acceptance probability is
the observation-likelihood ratio, so the process prior cancels. Replay follows
the existing predict-then-observe order, including stored conditional label
draws. The move does not rewrite the evidence estimator or the normalized
weights. A rejected proposal leaves the particle unchanged. Process-stream
state is not consumed by the proposal generator.

The likelihood-ratio contract and a four-frame admission contract pass,
including at least one accepted move and a distinct path identity. The first
frozen one-label 24+8 screen does **not** pass: **22/24** original comparisons
and **8/8** short diagnostics. Both `h1-drift-f16` repeats miss the unchanged
CDF gate, at **0.06373** and **0.06514** versus **0.05**. Worst mean error is
**0.1165 reference SD**, inside 0.25.

That first kernel reused the live path's label uniforms on the proposed bank.
A correction redraws each new label from its own conditional and leaves the
acceptance ratio as the observation-likelihood ratio. Contracts still pass.
The corrected frozen screen is again **22/24 + 8/8**. The same two repeats
miss, now at **0.05859** and **0.05050**. Worst mean error is **0.1029
reference SD**. Stop before the §21 long-history list. Do not retune the
gate, the proposal count, or the particle budget to recover those two rows.

A later identity check replays each finite particle's **stored** window
noises and label draws. On the four-frame contract that replay matches the
live observation likelihood (zero failures). The short-gate miss is therefore
not a bookkeeping mismatch on the live path. It is the proposed path: new
process noise, a new conditional label, and the old normalized weight kept in
place.

The tested implementation restricts the move to an equally weighted cloud,
immediately after a resample. Otherwise it skips the move and leaves normalized
weights on their original paths. This is a conservative implementation scope,
**not** a general theorem that invariant MCMC requires equal particle weights;
the exact finite-state control in the evidence side study makes that distinction
explicit. Correctness still requires the actual target and full proposal/
auxiliary-variable accounting. With that restriction the
frozen one-label screen passes **24/24 + 8/8**. Worst mean error is **0.0940
reference SD** and worst CDF error is **0.0399**. The previous `h1-drift-f16`
misses are inside the gate (CDF **0.0297** and **0.0399**). This authorizes
the §21 long-history comparison for this restricted kernel only. It does not
qualify coverage, deadlines, or production. Screen directory:
`/var/tmp/hexapod-rbpf-path-rejuvenation-v3-20261020-01`.

That long-history comparison commits **16/16** and does **not** meet the
§22 retention rule. f512 worst CDF SD is **0.290** (drift) and **0.261**
(missing), against the independent baseline **0.260/0.307**. Drift is worse.
Model-weight SD is **0.290/0.285**. Original ancestors still reach one and
the largest ancestor mass still reaches one. The recorded path-identity counts
stay above 200 because an accepted move assigns a new identity; they are not
a count of surviving evidence-carrying lineages. Reject this kernel as a
long-history solution. Decision record:
`docs/testing-baselines/hardware/fusion-rbpf-equal-weight-rejuvenation-decision-2026-10-20-01.json`.

Decision record:
`docs/testing-baselines/hardware/fusion-rbpf-path-rejuvenation-decision-2026-10-20-01.json`.
The screen archive is the matching `.tar.xz`. This rejection does not withdraw
the §24.2 coupled-resampling result, which remains promising and unresolved.
It also does not open held-out F or change production.

The long-horizon blocker is still model-evidence Monte Carlo variability plus
ancestor collapse. A single prior-proposal move per window is not a sufficient
rejuvenation. Do not stack another uniform-coupling flag on §24.2.

## 26. Eight-replica evidence resolution

The two-replica filter already passes the short screen. Its f512 model-weight
between-stream SD is **0.260** (drift) and **0.307** (missing) across eight
streams. This batch does not change the transition, the label law, or the
gates. It runs the same one-label histories with **eight** independent
evidence replicas per original model instead of two. Replica weights still
divide the original node prior and pool by unnormalized evidence. Replica 0
and 1 keep their historical seeds. No coupling flag and no rejuvenation flag
is combined with this budget.

Predeclared decision, fixed before the runs: retain the larger budget as an
evidence-resolution improvement only if **both** profiles reduce f512 worst
model-weight between-stream SD by at least the fourfold-replica factor, to
**≤0.130** and **≤0.1535**. Otherwise stop buying more replicas. Ancestor
collapse inside a replica, ESS, and the short accuracy screen are reported if
measured and are not substitute passes. This is not a resolved posterior
reference, a deadline qualification, or a production change.

### 26.1 Result: stop buying replicas

All **16/16** one-label runs commit 256/256 windows. The twelve-population
worker pool is unchanged; this diagnostic uses the asynchronous path. f512
worst model-weight SD is **0.2072** (drift) and **0.1635** (missing). Neither
meets the predeclared bound. The reduction is real but far short of fourfold
averaging, and at least one population in each profile still has a single
original ancestor. CDF between-stream SD falls to **0.2058/0.1907**, which is
not the retention rule and is not a coverage pass.

Stop this budget path. Eight independent replicas do not resolve long-horizon
model evidence. Decision record:
`docs/testing-baselines/hardware/fusion-rbpf-evidence-replicas8-decision-2026-10-20-01.json`.
The history archive is the matching `.tar.xz`. Coupled resampling in §24.2
remains the promising but unqualified long-history result. Production and the
accuracy gates are unchanged.

## 27. Independent short-reference cross-check — completed, not promotion

This follows the offline evidence-resolution side study, independently of the
newer §§24–26 candidates. The immutable source is `h1-drift-f16`, SHA-256
`6b5b2306b85c76b27c68853d25209042c44d6660eb5b66bc181f34152606dc0a`.
The reference model sources shared with the separately frozen particle-pool
build match byte-for-byte. Both isolated Release and AddressSanitizer/
UndefinedBehaviorSanitizer builds pass their reference, collapsed-temperature,
context-slice and full-trace validation controls.

The predeclared two new roots each complete four chains, 1,024 warmup and
4,096 retained draws per chain: **32,768 retained cold states total**. Every
retained record is reconstructed to check all means, the complete covariance,
both truth-CDF limits and node/label probabilities. No successful chain subset
is selected and no ladder, target or seed is tuned after observing scores.

| Diagnostic | Result |
| --- | ---: |
| Worst CDF difference between the two new runs | 0.01947 |
| Worst CDF difference, new MCMC average vs evidence pool | 0.01284 |
| Worst mean difference, MCMC average vs pool, in old-reference SD | 0.01895 |
| Worst CDF difference, MCMC average vs old frozen source | 0.02429 |
| Old indexed candidate vs old frozen source | 0.06543 |
| Same indexed candidate vs new MCMC average | 0.04610 |
| Largest single-run reported CDF batch MCSE | 0.00754 |
| Largest combined two-run CDF MCSE diagnostic | 0.00531 |

Classical split-Rhat maxima for mean/CDF/node diagnostics are below **1.0016**.
These finite diagnostics are not proof of global mixing. In particular, a
point difference of 0.04610 does not robustly settle a 0.05 gate while the
reference MCSE is of comparable size to the remaining margin. Do **not**
retroactively rescore §23, call the old reference wrong, promote another
candidate, or claim long-history coverage. This case establishes that the
borderline short-screen rejection is reference-sensitive. The much larger
f512 computational dispersion remains a separate real blocker.

### 27.1 Stream audit and preserved preflight failure

The first preflight stopped before sampling because it required every model
stream in the already captured particle pool to have a separate generator
reservation. Pool run 15, models 1 and 3, replica 0 start only **two generator
increments** apart. Preserve that dependence; do not rename those two streams
independent or discard the run. The pool's ratio-MCSE unit is a whole run,
already containing all models, not a model population.

The corrected audit retains **exactly the originally declared MCMC roots**;
there is no seed search. Minimum cycle separations are >2³² between distinct
pool runs, between new MCMC roles, and between each new role and the pool.
Minimum cross-run pool separation is about 4.82×10¹³ increments. The original
eight-stream f512 cohort also has no such close within-run or cross-run pair
(minimum within-run about 6.73×10¹⁴). This particular pool diagnostic therefore
does not explain away the long-history collapse. Finite cycle separation is
not a general PRNG independence proof or an unlimited stream reservation.

The reusable cross-check runner records each category, preserves the earlier
preflight failure, and has negative controls for cross-run and new-reference
overlap. Its `--prepare-only` output exactly reproduces the executed commands
and reservations. Nothing changes the historical raw artifacts.

### 27.2 Exact move controls and the next correctness constraint

`relative_navigation_resample_move_oracle_contracts` exhaustively checks a
32-state law (**5,254 checks**). It verifies proposal/Hastings accounting,
weighted invariance and the inability of a local window move to recreate an
absent old boundary. This is not proof about a continuous implementation.

The follow-on
`relative_navigation_full_history_particle_gibbs_oracle_contracts` exhaustively
checks **six models × four full trajectories** with two conditional-SMC
particles (**223 checks**). Both good/fault branches remain in each observation
law. It verifies:

- Full-history conditional SMC preserves each model's trajectory posterior.
- Swapping the conditioned particle's slot leaves the transition law unchanged.
- Dropping ancestor likelihood weights deliberately violates the target.
- Full-history proposals can restore a missing initial boundary.
- A full-history sweep followed by an **exact conditional model update**
  preserves the complete joint target and corrects deliberately wrong model
  weights in this finite example.
- Even perfect within-model trajectory mixing leaves deliberately wrong,
  frozen historical model weights wrong. A particle move is not automatically
  a repair of past marginal-likelihood estimates.

This is the next implementation constraint, not another runtime gain or budget
change. A continuous candidate must specify how it revises *both* old boundary
support and the model probabilities, with complete target/proposal accounting.
Do not combine fresh path IDs with unchanged unreliable model evidence and
call that rejuvenation solved.

The relevant method families are [particle MCMC](https://www.stats.ox.ac.uk/~doucet/andrieu_doucet_holenstein_PMCMC.pdf)
and [particle Gibbs with ancestor sampling](https://jmlr.org/papers/volume15/lindsten14a/lindsten14a.pdf).
They motivate a full-history conditional-SMC kernel, but neither guarantees a
50 ms deadline or mixing for this particular collapsed, shared-input model.
Our finite oracle implements ordinary particle Gibbs, **not** ancestor sampling.

### 27.3 Next implementation sequence — authorized software-only continuation

1. Implement an **offline, short-history** full-target refresh driver. Retain
   the original nuisance prior and process increments, every raw fault label,
   initial motion prior and full conditional Gaussian motion. A retained
   trajectory must include its old boundary/initial nuisance state; a current
   Gaussian summary alone is not a full-history reference path.
2. Derive and test the conditional-SMC incremental weight and model-conditional
   density against the existing collapsed full-target likelihood. A direct
   exact six-model conditional update, or a correctly extended-target
   pseudo-marginal scheme, is required; simply keeping old evidence weights
   after refreshing each bank is insufficient. No equal posterior averaging.
3. Validate replay-likelihood identity, both label branches, conditioned-path
   retention, particle permutation, physical-domain rejection, and negative
   ancestor/model-weight controls before scoring. Non-Markov dependencies
   introduced by marginalized motion require the full future factors if
   ancestor sampling is later added; do not use only a local transition ratio.
4. Use the already open f4/f8/f16 data and independent reference diagnostics.
   Keep point scores and reference-precision sensitivity separate. A revised
   reference must be versioned and prospectively fixed, never substituted
   silently to turn historical reds green. Do not open F.
5. Only after algebra and short distribution checks pass, run the same frozen
   long histories, report model-evidence/functional variability and actual old
   support movement, and compare with §24.2. A target-invariant but poorly
   mixing kernel is still a rejection as a practical solution.
6. Only then consider bounded/interruptible worker scheduling, retained-state
   memory, original evidence age and 50 ms availability. No online integration
   or added authority is implied by an offline correctness result.

This batch does not buy another online replica budget or extend a local move
blindly. Reference uncertainty, historical model-evidence variability and
service deadlines stay distinct recorded gates. All production/default flags
remain unchanged.

## 28. Continuous full-history model-conditional replay — implementation

The next batch has started with a checked continuous-model interface, not a
runtime gain change. `relative_navigation_model_conditional_replay` reconstructs
the original fixture from its seed, profile and stimulus fingerprint. For
**every retained** original input-history/label pair it evaluates all six
model alternatives using their original prior probabilities, label priors,
physical domain and integrated Gaussian-motion likelihood. It returns
`p(model | full original input history, all raw labels, observations)`.

This conditional is **not** the marginal model evidence integral, a new online
filter, or permission to overwrite a particle population's normalizer. No
sampling, history selection, chain-occupancy reweighting or prior truncation
occurs. It provides the exact model-update density needed for §27.3's future
joint-history kernel; the continuous conditional-SMC sweep remains unimplemented.

The current implementation has **74** deterministic controls with an
independent two-dimensional Gaussian likelihood calculation for all six models
and both fault branches. It rejects empty-domain conditionals and changed
packet identities. For every replayed model/input/label candidate, three
calculations are compared: cached observation Gram, dense motion precision,
and the original motion-row Gaussian factor. The selected source likelihood,
15-dimensional mean and 6×6 conditional motion covariance must also replay.
An invalid numerical reconstruction is an error, never silently interpreted
as an unsupported-domain zero.

The original frozen **4,096 retained states × six models = 24,576** candidates
pass in independently compiled Release and sanitized builds with **identical
JSON output**. Maximum likelihood-oracle difference is **5.69×10⁻¹⁴**;
selected source likelihood/state/covariance differences are **zero**. The
build uses the already isolated, byte-matched model sources and records the
hashes/build provenance of the reused common objects. The full follow-on
replay also passes: **32,768 retained states, 196,608 model candidates** across
both new MCMC traces; the same oracle maximum and zero selected-source
differences hold. All candidates in these particular traces are in domain;
the domain-rejection branch is separately controlled, not claimed exercised
by these traces. Wrong stimulus fingerprint, input dimension and stored
evidence each reject. All **five** new scoped CTests pass; this is not a
claim about a fresh complete repository verification.

The original short trace's mean conditional model probabilities are
approximately **[0.09715, 0.05602, 0.32745, 0.19920, 0.19534, 0.12483]**,
whereas its sampled model occupancies are
**[0.07324, 0.05273, 0.33887, 0.20996, 0.20801, 0.11719]**. This is a useful
variance-reduction/reference diagnostic; it does not establish a reference
or correct the online long-history evidence. Preserve both estimators and the
old scores. A future reference-only model marginalization must include full
conditional means, covariance and **both** CDF limits, with per-chain error
diagnostics—not only replace the six displayed weights.

### 28.1 Frozen artifacts and remaining boundary

Machine-readable decision and checksummed source/raw evidence:
`docs/testing-baselines/hardware/fusion-reference-resolution-report-2026-10-20-01.json`
and the matching `-source-` / `-evidence-` archives. They retain the original
preflight failure, unchanged subsequent roots, both independent build modes,
all 32 particle runs, all new cold traces, exact-oracle source/results and
the continuous model-conditional replay/negative controls. The new reusable
runner's prepare-only manifest matches the commands and reservations actually
used by the archived experiment script.

The next runtime-relevant boundary is still §27.3: a checked **joint-history**
refresh, not just a per-bank current-window move or reweighted display. The
replay seam supplies its model-conditional density; it does not implement
the conditional-SMC transition, restore a runtime bank's past normalizer, or
make the offline calculations meet the 50 ms deadline. Existing production
fusion/flow-aid source hashes, defaults, physical work and held-out seal remain
unchanged.

## 29. Original-law whole-history particle-Gibbs candidate — prospective

This batch implements an **offline** ordinary conditional-SMC sweep over the
original Gaussian input innovations and all raw fault labels, followed by the
exact six-model conditional update checked in §28. It is not the earlier
current-window move, not ancestor sampling, and never reads/replaces an online
particle bank's accumulated normalizer. Production and all gates stay unchanged.

At prefix `t`, use the original target
`gamma_t = phi(u_0:t) p(b_1:k(t)|model) Z_t(model,u,b) 1_D`.
Bootstrap proposals append original independent standard-normal process
innovations and Bernoulli labels. After resampling by preceding incremental
weights, the next log weight is **log Z_t − log Z_(t−1)**. The first prefix
uses log Z_t. The initial nuisance state is part of the retained/proposed
trajectory, not frozen at a discarded Gaussian boundary. Conditional particle
zero always inherits the reference path; zero-weight alternatives are not
removed or redrawn until valid. Numerical failures are not domain exclusions.
All Gaussian motion is integrated jointly, including overlapping exposures.

The subsequent model update uses
`log p(model) + log p(all raw labels|model) + log Z_T` for the same original
input coordinates. The common standard-normal input density cancels, not any
model evidence factor. Never substitute prior model weights or old PF evidence.
Both changes are staged with the random-generator state and committed only on
successful completion.

Before scoring, require original innovation-prefix basis identity, full-source
leading-observation likelihood agreement, telescoping weights, complete
reference-path retention, exact six-model probabilities, deterministic repeats,
invalid-state/RNG rollback, stale-ID and changing-prior rejection, and explicit
no-observation gap handling. The existing exact finite-state PG oracle remains
a separate design control, not proof of this continuous implementation.

First fixed experiment: the already-open **h1-drift-f16** source, **32
particles, four chains, 256 warmup and 1,024 retained draws per chain**, with
zero-input starts in models `{0,2,3,5}` and alternating all-good/all-fault
labels. Root: first eight SHA-256 bytes (little endian) of
`hexapod-full-history-pg-pilot-v1:20261020`. No seed search, particle-budget
retune or successful-chain selection. Validate every retained source row's
prefix likelihood before running. Freeze source/build/commands and run both
Release and sanitized correctness controls independently.

Report both CDF limits, complete covariance, six model weights, label
probabilities, old-initial-input changes, per-chain mixing diagnostics and
runtime. Compare unchanged 0.25-SD/0.05 point gates with the original frozen
reference; separately compare with §27's independent estimates to expose
reference sensitivity. A single case cannot qualify the development suite.
Do not run a long-history campaign if this pilot has a clear distribution miss.

The initial adapter deliberately respects the existing full-trajectory oracle's
**64-frame** bound. It does not pretend to replay f512 by shortening history.
If short accuracy passes, extend an exact chronological full-history likelihood
adapter and check it against this batch engine before the frozen f512 campaign.
No 50 ms availability, coverage or production authority follows from this work.

### 29.1 Ordinary PG pilot result — reference-sensitive miss, no long campaign

Both separately frozen Release/sanitizer builds pass contracts and replay every
one of the source's **4,096 retained rows × eight prefixes**. Maximum leading
observation-marginal likelihood error is **4.27×10⁻¹⁴**. The fixed pilot
completes and its **4,096 newly retained states** are independently reconstructed
in Python, including all 15 means, full covariance, both CDF limits, node and
label occupancies. Seven scoped CTests pass (not complete repository verification).

Worst mean error is **0.12205 frozen-reference SD**; CDF error is
**0.050048828125**, narrowly outside 0.05 on gyro-Z/roll. Against §27's new
MCMC average the worst CDF difference is **0.03033**, and against the particle
pool **0.02120**. These comparisons are diagnostics, not retrospective passes.
The largest candidate CDF MCSE is about **0.0122**, so a near-threshold point
score is not robust qualification. All four chains revise the initial input
(**257–313 changes over 1,280 scans**) and the model (**986–1,007** changes).
Model occupancies are approximately **[0.09497, 0.05322, 0.33008, 0.20215,
0.18994, 0.12964]**. The calculation takes about **51 s**, entirely offline.

Keep the fixed-budget miss and its raw output. No f512 campaign is authorized
by this pilot. Do not increase particles or draws simply to convert this score.
The full-history/model-update mechanism is now implemented, but ordinary PG
still relies on survival of ancestral paths. The following separate candidate
tests the literature's full-future ancestor update, not a threshold change.

## 30. Full-future ancestor sampling — separate prospective candidate

Add only the explicit test-local `--ancestor-sampling` option; ordinary PG
remains the diagnostic default. At each conditioned suffix, sample its ancestor
from the old particle array using
`log w_j + log Z_T(prefix_j, reference_suffix) - log Z_(t-1)(prefix_j)`.
The remaining original independent Gaussian/label-prior suffix factors are
common across candidates and cancel. The **entire** future marginalized-motion
likelihood and full physical-domain indicator must be recomputed. A local
transition, next-packet likelihood, or current-state-only comparison is not a
substitute. Preserve zero-weight array entries and reject structural/numerical
errors; only explicit domain exclusion has zero target density.

First extend the exact finite-state oracle to check ancestor-sampling
invariance for all six models and conditioned-particle slot permutations, plus
a deliberately wrong ancestor law that omits future likelihood. Then require
continuous deterministic repeats and exercised ancestry changes, independent
Release/sanitizer controls, full prefix replay, and default-off retention.

Fixed pilot: same source and **32 particles / four chains / 256 warmup /
1,024 draws**, same dispersed starts. New root is first eight little-endian
SHA-256 bytes of `hexapod-full-history-pgas-pilot-v1:20261020`, fixed before
execution. No seed search, fallback, budget sweep or authority change. Record
future-density evaluation counts separately from actual changes of the
original input. A changed ancestor index is not necessarily restored old
support. Independently reconstruct every retained result and retain old/new
reference comparisons separately. Do not launch long histories on a failed
short distribution screen.

### 30.1 Pilot result and fixed full development screen

The same-budget full-future PGAS pilot completes and passes its frozen short
point screen: worst mean error **0.05259 reference SD**, both-CDF maximum
**0.0407715**. Against the independent MCMC average the largest CDF difference
is **0.01648**. Maximum candidate CDF batch MCSE is **0.00822** and classical
CDF split-Rhat **1.00077**; these are diagnostics, not mixing/coverage authority.
All four chains change their original initial inputs **1,213–1,228 times in
1,280 scans** (ordinary PG: 257–313). There are **286,720 full-future ancestor
likelihood evaluations per chain**. Changed genealogy is reported separately.
The calculation takes about **141 s**, not a realtime pass.

Both new frozen build modes pass original-prefix replay on all 4,096 source
rows. The finite-law ancestor oracle passes **442** controls including a
deliberately incorrect future-factor omission. Continuous contracts pass
**60,889** checks (mostly exact original-basis/prefix identities). All seven
focused CTests pass. The ordinary-PG option-off replay agrees on **497,269**
existing values, excluding elapsed time and allowing new diagnostic keys.

Prospective next screen, fixed before execution: the same **24 comparisons**
(h0/h1 drift, h2/h3 missing; f4/f8/f16; two computational repeats each) plus
**eight h2-missing-f4** computational diagnostics. Same 32 particles, four
chains, 256 warmup, 1,024 draws, same dispersed starts and full-future AS.
Per-request roots are first eight little-endian SHA-256 bytes of
`hexapod-full-history-pgas-screen-v1:20261020:{key}`; accuracy keys are
`h{h}-{profile}-f{frames}-r{repeat}` and diagnostics
`h2-missing-f4-d{repeat}`. Audit actual sampler roles across all requests and
truth/camera/PIT streams before running, without seed search. Run at most four
independent offline requests concurrently; timing here is not a deadline score.

Freeze the full denominator, every input hash, binary/build/source identity
and commands first. Preserve every process/admission failure and every red
score. Independently reconstruct all retained moments, full covariance, both
CDF limits and model/label occupancies for every completed request. The 32
computations reuse **four** open truth histories; they are not 32 coverage
trials. Do not tune or promote from a clean subset. Only a complete short
screen pass permits the next exact-likelihood/long-horizon adapter batch.

### 30.2 Completed development screen — retain, not promote

All **24/24 accuracy comparisons + 8/8 computational diagnostics** complete
and pass. Worst mean error is **0.08259 frozen-reference SD** and worst
both-CDF error **0.03125**, against unchanged 0.25/0.05 gates. Every request's
**4,096 retained states** is independently reconstructed: **131,072 retained
records total**, including means, complete covariance, both CDF limits and
six-model/raw-label occupancies. There are no process failures, discarded runs,
retries or changed roots. This reuses four open histories, not new coverage data.

The whole-history/model-probability mechanism now clears the complete short
development screen. The §29 ordinary-PG miss remains a miss; no old reference
or rejected method is rescored. Both independently frozen build modes and all
eight new/focused CTests pass. The option-off result retains **497,269** existing
values exactly. Production/defaults, confidence/control authority and F remain
unchanged. This is a numerical short-screen milestone, **not** practical fusion
or long-history mixing/deadline qualification.

Frozen source, commands, all raw pilot/screen outputs, original input traces,
negative controls and default retention are indexed by
`docs/testing-baselines/hardware/fusion-full-history-pg-report-2026-10-20-01.json`
and the matching source/evidence archives.

## 31. Next batch — exact chronological likelihood adapter

The successful short screen permits this batch. The present dense trajectory
oracle is deliberately capped at 64 frames; do not increase that limit and
call the existing code a bounded online implementation. Its repeated full
Gaussian Gram calculations are also much too expensive for the 50 ms target.

1. Add a test-only full-history **fixed-input/fixed-label** replay using the
   existing conditional Gaussian motion separator, starting from the original
   initial Gaussian law on every replay. Keep the full original input/noise
   history and all labels externally; exact clone marginalization is not
   permission to freeze/discard old nonlinear uncertainty.
2. Preserve the original standardized innovation coordinates. Do not assume
   that a separately factored 6D process covariance uses the same Gaussian
   coordinates as the original 10D process root. Derive/check the original
   block basis and accumulation order against the dense model. Include
   initial motion/input correlation and all six calibration alternatives.
3. Propagate the six-dimensional conditional motion state and recent position
   clones, applying each retained raw label with its original noise covariance.
   The replay returns the selected-label likelihood **without** adding label
   priors twice, and exports current conditional means/covariance. The joint
   model update must still include the original model and complete label priors.
4. Preserve domain checks at **every prediction**, including no-observation
   gaps. The original full trajectory checks beam/range geometry at every
   adjacent knot, not only at retained raw exposures. Individual roll/pitch
   bounds alone are not the combined beam-angle constraint. Classify numerical
   errors separately from declared zero-domain density.
5. Retire Gaussian clones only from a complete declared future-exposure
   frontier, independent of observations, weights or wall time. Preserve the
   accumulated full-history likelihood and persistent camera-bias covariance.
6. Compare every original retained source history against the dense/original-H
   oracles at f4/f8/f16 and the already-open f64 cases, all models and both
   fault branches. Add gap, overlapping exposure, stale-ID, extreme-domain,
   malformed input and covariance controls. No jitter, new bounds or F opening.
7. Only after likelihood/moment/domain parity passes, connect the adapter via
   explicit test-local hooks and require **same-stream** short PG/PGAS output
   retention. Any floating-point acceptance divergence must be measured and
   separately rescored, not mislabeled exact retention.
8. Generalize raw-label/path storage beyond 64 labels before f512; do not mask
   away old bits or shorten the target. Then repeat the frozen long histories
   with computational dispersion, real old-input movement and model weight
   diagnostics. A short-screen pass does not authorize claiming resolved f512.

Full-future ancestor sampling itself can scale poorly with history length.
After correctness is established, evaluate exact computational options such as
deterministically scheduled partial AS or MH-within-AS, with the **full** target
ratio retained. Do not introduce future-likelihood truncation silently. The
[PGAS paper, §6](https://jmlr.org/papers/volume15/lindsten14a/lindsten14a.pdf)
discusses these computational alternatives; their usefulness here remains to
be measured. Worker scheduling, 50 ms evidence age and coverage stay separate
subsequent gates, never inferred from these offline runs.

### 31.1 Implementation started — original-coordinate chronological replay

Added a standalone test-local likelihood adapter and CTest. It reconstructs
the original 10D process root and original Gaussian-split local basis, rather
than substituting a differently rotated 6D input root. Every replay restarts
from the original correlated initial Gaussian, retains all supplied nonlinear
innovations and labels, and marginalizes only Gaussian clones using the complete
future schedule. Every prediction checks physical and beam/range geometry,
including missing slots. Invalid inputs/identities are distinct from domain-zero
paths; no production filter, default or authority changes.

Initial algebra contracts pass: **34,766 checks / 576 fixed-history comparisons**,
all six models at f4/f8/f16/f64, both fault branches, correlated initial motion,
overlap/frontier retirement and a combined beam-angle failure inside the missing
gap. Worst absolute log-likelihood difference is **6.41e-8** in this deliberately
correlated algebra stress test, current mean **3.39e-12**, covariance **1.76e-18**.
The declared likelihood tolerance remains `1e-8 * (1 + abs(logZ))`, means `1e-9`
and covariance `1e-10`; this is numerical equation parity, not bitwise identity.

The first complete original h1-f16 source audit passes all **4,096 retained
paths × six models**, maximum absolute log-likelihood difference **7.18e-12**.
The separately frozen Release build now passes the complete **16-source**
f4/f8/f16/f64 audit: **65,536 retained paths × six models = 393,216 fixed-law
evaluations**, with no removed paths or changed source fixtures. Worst absolute
log-likelihood difference **3.05e-10**, current mean **2.31e-13**, covariance
**5.98e-18**. The sanitizer build also passes contracts and its full h1-f16 source
audit. No f512 or realtime qualification is implied.

### 31.2 Explicit offline sampler integration — validated

The complete source parity screen permits the explicit test-local likelihood
hook. `--chronological-likelihood` changes only fixed-history evidence and
conditional current-motion export. Prefix/full-future PGAS calculations still
retain all original inputs, every raw label, the complete future likelihood
ratio and all six model alternatives. Empty hooks retain the original dense
path; partially configured or non-finite hooks reject rather than silently
zero-weighting. The original dense model and source fixtures remain unchanged.

Integration contracts pass: same-stream PGAS path/label/model decisions and RNG
state agree over the fixed paired scans. Both frozen Release/sanitizer builds
pass every h1-f16 source prefix, using both dense and chronological paths.
Default-off exact retention, the same-stream h1-f16 pilot and the complete
original 24+8 short screen pass (§31.5). Gaussian arithmetic is compared with
explicit tolerances and all retained summaries are independently rescored;
changed path decisions would be counted, not called bitwise retention.

### 31.3 Wide-label foundation — next prerequisite started

Added identity-bound complete raw-label storage with exact prefix/reference-
suffix joins. It preserves all 512 labels in contracts, refuses stale/duplicate
IDs and non-Boolean labels, and rejects rather than truncates wide histories
at the legacy `uint64_t` conversion boundary. Every <=64 mask round-trips and
its prior accumulation retains legacy arithmetic. **5,945 contracts pass.**
This is a storage foundation, **not** a generalized sampler or an f512 run.

Next implementation sequence, contingent on the complete short adapter screen:

1. Connect wide label storage to path state, conditional-SMC prefix/splice logic,
   complete label priors and output occupancy; retain <=64 same-stream results.
2. Construct long original-innovation schedules without increasing the dense
   oracle's caps. Validate process bases and initial correlations through f64
   against the unchanged oracle before using the new long schedule.
3. Export all original labels/IDs and full input paths in machine-readable form;
   independently reconstruct summaries without `uint64_t` masking.
4. Freeze the previously open f512 histories and computational-role denominator
   before evaluating mixing/model-weight dispersion. Old-input movement, all-six
   model occupancy and failure accounting remain mandatory.
5. Measure full-future AS cost separately. Any partial-AS/MH-within-AS optimization
   must preserve the complete target ratio and pass finite-law controls first.
   No future truncation, new noise floor, revised bounds or hidden product gate.

Coverage and the 50 ms asynchronous-worker deadline remain separate later gates.

### 31.4 Long original-innovation schedule — coordinate foundation

Added a constant-cadence test-local schedule defined by a **two-step original
model**, without raising any dense-model cap. It retains all **513 initial/
process blocks** for 512 frames and uses separate original Gaussian coordinates
at every step; only the identical basis is reused. It rejects variable cadence
rather than guessing a new basis. Zero-rank input walk is supported without
invented innovations. **15,104 contracts pass**: all six models, correlated
initial uncertainty, f4/f16/f64 expansion **bitwise identical** to the unchanged
dense oracle, original physical error increments, last-block retention, no
future-to-past leakage and transactional malformed-input rejection.

This is the second long-history **storage/provenance prerequisite**, not an f512
likelihood or posterior result. The complete chronological replay and path
kernel still need to consume these wide labels/blocks together, with long-form
export and independent reconstruction. The current PG/PGAS driver remains capped
at 64 frames. Separately compiled Release/sanitizer schedule drivers both pass,
using hash-verified frozen original support objects. The full short adapter
screen also passes (§31.5).

### 31.5 Completed adapter screen — retain, not promote

The identical-command/identical-root chronological PGAS pilot passes and keeps
all discrete input/label/model choices. Option-off retains **497,277 existing
values exactly**, excluding elapsed time and allowing the new diagnostic key.

The complete **24/24 accuracy + 8/8 computational diagnostic** screen passes,
with **zero changed path rows** across all **163,840 warmup + retained rows**.
All **131,072 retained records** are independently reconstructed, including full
posterior covariance, both CDF limits and model/label occupancy. Worst mean error
is **0.08259 frozen-reference SD**, worst both-CDF error **0.03125**; unchanged
gates remain 0.25/0.05. No failed process, discarded run, retry or changed seed.
These reuse four open truth histories, not 32 independent coverage trials.

Against the original engine, worst same-state differences are log-likelihood
**8.09e-12**, current mean **2.04e-14**, covariance **5.46e-18** and model probability
**1.87e-12**. Discrete path choices are exact; Gaussian results are **not** claimed
bitwise identical. Thirteen focused CTests pass, alongside frozen optimized/
sanitizer builds and the two long-storage prerequisites. Production source
hashes, defaults, authority, held-out seal and dense-model caps remain unchanged.

Frozen sources, every command/input checksum, raw pilot/screen outputs, negative
controls and retention reports are indexed by
`docs/testing-baselines/hardware/fusion-chronological-likelihood-report-2026-10-20-01.json`
and matching archives. This completes the chronological-likelihood adapter batch,
not practical online fusion. Next connect the verified wide label/innovation
foundations to a complete long replay and path kernel, retaining <=64 same-stream
results before any f512 sampler experiment. No long mixing, uncertainty coverage
or 50 ms worker deadline qualification follows from these offline scores.

## 32. Wide chronological replay — 2026-10-21

The verified wide-label and original-innovation foundations are now connected
to a separate **test-only fixed-input/fixed-label likelihood** through 512 frames.
The original dense model and existing <=64 PGAS driver remain unchanged. This
reuses the constant-20ms original synthetic fixture law, not an arbitrary live
schedule. No protocol/default/production switch is introduced.

The replay starts from the original correlated initial Gaussian, uses every
original process innovation, keeps all raw labels/IDs and checks physical plus
beam/range geometry on every prediction, including missing slots. Only Gaussian
clones retire, from the complete declared future schedule (precomputed suffix
frontier). Selected-label likelihood excludes label/model priors, which remain
the future sampler's responsibility. Optional nonlinear-path export is audit
data only; it does not create control authority.

### 32.1 Independent long Gaussian elimination check

Added a full-batch oracle that **does not call** chronological Gaussian
prediction, conditioning or retirement. It constructs integrated-acceleration
covariances analytically in displacement-increment coordinates, retains the
original initial velocity/camera-bias correlations, builds all overlapping
observation cross-covariances, and performs one full dense Cholesky solve.
This avoids subtracting large accumulated position covariances for short camera
exposures. No jitter, new covariance floor or new prior is used.

The oracle shares the supplied nonlinear input/yaw path; original-coordinate
nonlinear parity is separately checked against the unchanged <=64 adapter.
Do not describe the Gaussian oracle as an independent nonlinear simulator.

Initial contracts pass **208,800 checks / 252 comparisons**, including **36
512-frame batch comparisons**: all six calibration alternatives, both drift/
missing histories, correlated initial uncertainty, all-good/alternating labels
and a changed last label beyond bit 64. The late-label change has an explicit
nonzero likelihood effect. Worst absolute likelihood difference **9.32e-7**,
current mean **2.74e-11**, covariance **6.91e-16**. The existing tolerances remain
`1e-8 * (1 + abs(logZ))`, `1e-9` and `1e-10`; no gate is loosened.

### 32.2 Admission screen passed; next dependency

Both independently frozen Release/sanitizer builds pass all **208,800 contracts**
and 36 long batch comparisons. The complete existing **16-source** f4/f8/f16/f64
compatibility audit passes **65,536 retained paths × six alternatives = 393,216
comparisons** against the previously validated adapter. Maximum differences in
selected-label likelihood, current mean and covariance are all **exactly zero**.
The sanitizer build also passes the complete h1-f16 source audit. There are no
new data roots or discarded old paths. All **14 focused CTests** pass; this is
not a full-repository verification claim.

The first independent optimized driver build stopped on a compiler bounds
warning in the late-label test's `back()` access. The test now uses checked
access. That failed build's source and logs are preserved; the new build is
separate, and no numerical miss was retried or removed. No inference equation,
tolerance or random stream changed to resolve the build warning.

The wide replay is admitted for **test-local** generalized-kernel work. Frozen
sources, commands, every source hash/audit output and the failed-build record
are indexed by
`docs/testing-baselines/hardware/fusion-wide-chronological-likelihood-report-2026-10-21-01.json`
and its matching source/evidence archives.

The next batch is **wide path-state / conditional-SMC / full-future AS integration
and long-form posterior export**. Preserve exact <=64 discrete choices before
running any f512 sampler experiment. Fixed-history likelihood parity is not
posterior mixing, coverage or deadline qualification. Production source hashes,
all original gates and F's seal remain unchanged.

### 32.3 Next kernel batch — preserve the incremental boundary

1. Add an identity-bound prefix snapshot containing the conditional Gaussian
   separator, nonlinear current errors/yaw, input/label prefix metadata, model
   identity and accumulated selected-label likelihood. Retire positions using
   the **full declared future exposure frontier**, not a completed short prefix's
   terminal frontier. A completed standalone prefix can retire down to one
   position; blindly caching that output loses a position needed by the next
   overlapping exposure. This must have an explicit negative control.
2. Validate extending every cached prefix against restarting the complete wide
   replay, all six models, missing slots and changed labels. Changing the
   calibration model invalidates the cache and requires original-law replay;
   do not reuse a different model's Gaussian evidence or covariance.
3. Port conditional-SMC state, prefix/reference-suffix joins, full-future ancestor
   weights, complete label priors and posterior export to the verified wide
   representations. Require <=64 same-stream retention before long inference.
4. Retain full-future AS as the correctness baseline. Measure its actual long
   computational cost before freezing the f512 sampling budget. If exact
   partial-AS or MH-within-AS is needed, give it an explicit separate option
   and finite-law invariance controls; preserve the **complete future ratio**.
   No future truncation or silent change of sampler is permitted.
5. Only then freeze computational repeats on the already-open long histories,
   complete model/input/label diagnostics and independent reconstruction. Do
   not call fixed-history likelihood accuracy a long-posterior mixing result.

## 33. Incremental replay boundary — 2026-10-21

Implemented an immutable, identity-bound prefix snapshot. The cache keeps the
complete supplied original-input and fault-label prefix, model identity,
conditional Gaussian separator and accumulated selected-label likelihood.
It retires positions from the **complete future exposure schedule**, retaining
two positions before overlapping observations and one only at the terminal
horizon. Inputs/labels remain revisable: changing old values restarts original-law
replay, rather than freezing old uncertainty or reusing a stale cache.

Both independently frozen Release and ASan/UBSan builds pass **35,712 checks /
2,652 bitwise comparisons**, all six alternatives, drift/missing schedules and
extensions through f512. Negative controls reject changed old input/labels,
non-finite input, wrong model identity and a prematurely retired overlap knot.
Future observation changes do not affect an earlier prefix. All 16 original
source audits pass **393,216** final likelihood/mean/covariance comparisons with
exactly zero differences; the sanitizer also passes the full h1-f16 audit.

Independent evidence directory:
`/var/tmp/hexapod-wide-prefix-replay-validation-20261021-01`.
This establishes the cache boundary, not long inference or online availability.

## 34. Wide PG/PGAS integration — 2026-10-21, in progress

The separate test-local wide kernel now uses that incremental boundary, all
original innovations, full identity-bound fault histories and exact six-model
Gibbs probabilities. Full-future AS splices the retained original prefix with
the entire reference suffix and evaluates `old_weight + full_logZ - prefix_logZ`.
No future factors, calibration alternatives or old raw labels are discarded.

Initial contracts pass **128 paired same-stream PG/PGAS scans**, including exact
input paths, labels, model choices, RNG states, incremental weights and current
Gaussian output. Four f512 scans exercise ordinary PG and full-future AS on both
drift/missing histories; these are plumbing controls, **not mixing evidence**.
The export preserves complete long labels and independently checkable state
moments. Existing <=64 bitmask arithmetic is unchanged; long state-only scratch
summaries do not use a truncated label mask.

The first independent optimized kernel build stopped on a bounds warning in
the late-label summary test's unchecked `back()` access. That failed source/log
is retained. Checked access repairs the test without changing equations,
tolerances, random streams or scored sampling outcomes. The fresh independent
Release/sanitizer build is a separate artifact, not an inference retry.

Next admission sequence (no production change):

1. Successful independent Release/sanitizer contracts and strict export validator.
2. Fixed h1-f16 same-stream pilot, unchanged roots and 0.25 SD / 0.05 CDF gates.
3. Complete inherited 24+8 short screen, all retained records reconstructed.
4. Only if all pass, freeze a small full-future-AS **cost pilot** on already-open
   f512 seed 771263. Long context supplies stimuli/diagnostic truth, not a
   qualified reference. All long reference point-pass fields remain null.
5. Use measured cost and old-path/model diagnostics to choose the next kernel
   batch. If needed, exact partial-AS/MH-within-AS requires separate finite-law
   invariance controls and the same complete future ratio. Do not truncate it.

The runner freezes inputs, commands, denominator and roots before execution,
retains failures and performs no automatic retries. Production hashes, all
original gates, worker deadline and F's seal remain unchanged.

Independent build admission is complete: Release and ASan/UBSan both pass
**2,861 contracts**, with all 128 paired scans and four long plumbing scans.
All **17 focused CTests** pass, including seven positive/corruption controls
for independent long export reconstruction. This is not full-repository
verification. The fixed short pilot is the next scored experiment.

The first scored pilot and complete **24+8** screen pass with zero changed
input/label/model paths. Worst mean difference is **0.0825896 reference SD**,
both CDF limits **0.03125**, and all **131,072** retained records are independently
reconstructed. These are four reused truth histories, not 32 coverage trials.

The subsequent long launch stopped **before sampling**: the established long
context stores its fixture fingerprint as an unsigned JSON integer, whereas
the short cold-trace contract stores a decimal string. The reader incorrectly
applied the short contract to both. The CLI now keeps each established format
strict, with six positive/malformed-format controls. This is input-format
repair, not a changed fixture or sampling recipe. The failed launch remains
preserved. A new frozen binary must pass Release/sanitizer and the fixed pilot
plus complete short screen again before the same long cost pilot is restarted.
No numerical miss is erased or seed changed. The kernel/model sources are
unchanged by this CLI repair.

Added offline computational-movement analysis of **every** original innovation,
model indicator, raw label and conditional state mean. Frozen trajectories,
between-chain disagreement and a changing final input/label have explicit
controls. Constant indicators are not convergence certificates; undefined
split R-hat is retained as null rather than converted into a pass. This is
diagnostic only and adds no new posterior/mixing threshold.

The typed-reader build again passes the pilot/complete short screen unchanged.
Its long launch also stops before sampling: the older long producer initializes
its fingerprint with `1469598103934665603`, not standard FNV-1a's
`14695981039346656037`. This was another compatibility defect, not changed
observations. Preserve that producer's exact numeric fingerprint and separately
export a standard-basis checksum. Both regenerated long profiles now pass
sampling-free `--validate-context`, including original diagnostic truth. Drift
checksums are legacy **8136043053570179591** / standard **8830526444669300301**;
missing legacy **3996707001556613865** / standard **8432060675158448091**.
A deliberately changed checksum is rejected. The runner now freezes and runs
these context-only preflights before sampling; both build modes check them too.
The second failed launch remains preserved. Rebuild/repeat short admission
with the final binary before restarting the unchanged long recipe.

Final-binary admission is complete: both independent build modes pass **2,869
contracts**, all three context-only preflights and deliberate corrupt-checksum
rejection. Its pilot and complete **24+8** short screen pass again: **131,072**
retained records independently reconstructed, zero changed path rows including
warmup, worst mean **0.08258957163574326 SD**, both CDF limits **0.03125**.
No roots, priors, domain, numerical gate or experiment denominator changed.
All earlier builds, short runs and both failed long preflights remain retained.
The fixed long drift/missing cost pilots follow sequentially with this exact
binary; reference/mixing/coverage/deadline flags remain false.

## 35. Exact ancestor-cost reduction: finite proof first — 2026-10-21

The [PGAS paper, §6.1, equations 19–21](https://jmlr.org/papers/volume15/lindsten14a/lindsten14a.pdf)
permits replacing the exact ancestor draw with an invariant MH transition.
It retains the target while avoiding evaluation of every candidate's future
weight. This does **not** mean truncating the future likelihood or omitting a
proposal correction. The paper also describes occasional AS; those choices
have different mixing/cost and must remain explicit, separately scored options.

Extended the existing exhaustive six-model/four-path oracle with one forced
two-index MH ancestor move. It verifies row normalization, reference-slot
permutation, each model's conditional target and the combined exact model Gibbs
target. Omitting the future factor deliberately fails invariance. A separate
three-index asymmetric proposal verifies the Hastings correction and detects
its deliberate omission. Both independent optimized and ASan/UBSan builds pass
**669 checks**. Existing continuous PGAS equations are unchanged; this is not
a continuous MH-AS implementation or a mixing/performance score.

If full-future-AS cost proves the next bottleneck, implementation must:

1. Keep the current complete-future option as the correctness comparator.
2. Declare a separate MH-AS option, fixed proposals/step count and RNG role.
3. Start from the valid conditioned ancestor and compute full original-law
   `log rho[j] - log rho[current] + log q(current|j) - log q(j|current)`.
4. Reject an outside-domain proposal without redrawing or renormalizing the
   physical prior. Numerical/model errors remain errors, not zero likelihood.
5. Bind any reused continuation likelihood to the exact original prefix,
   suffix, labels and model; test against restart before calling it a cache.
6. Complete the inherited short pilot/24+8 screen and computational repeats
   on already-open long histories. The different random choices are not
   expected to preserve the full-AS trajectory bitwise; accuracy gates stay.
7. Keep long posterior qualification, coverage and 50 ms worker age separate.

Finite evidence directory:
`/var/tmp/hexapod-mh-as-finite-validation-20261021-01`.
No MH option has been connected to the wide sampler or production estimator.

Do not present generic elliptical slice/pCN/context-AIS as a new untried fix:
the campaign already retains those implementations and failed/mixed screens,
including context-AIS's 32/32 numerical completions with unresolved accuracy.
The proposed MH step here changes the **ancestor-index conditional of the new
whole-history PGAS kernel**, not those rejected old input proposals or model
evidence recipes. Its benefit must still be measured; finite invariance alone
does not establish useful mixing.

## 36. First complete long PGAS cost pilot — 2026-10-21

The admitted final binary completes the drift context at f512 with the frozen
**four particles, four chains, 16 warmup + 64 retained scans/chain**, full-future
AS and root **14526275529839270744**. The complete original model remains in
the target. The previous RBPF result supplies only the already-open stimulus
and diagnostic truth, not its posterior weights or a qualified reference.

| Drift diagnostic | Observed |
| --- | --- |
| Runtime (one offline process) | 447.763537027 s |
| Independently reconstructed retained records | 256 |
| Original input coordinates / raw labels per record | 1,026 / 512 |
| Initial-input changes, all 80 scans per chain | 38 / 41 / 28 / 37 |
| Initial-input changes within retained rows | 29 / 32 / 23 / 30 |
| Initial-coordinate descriptive split R-hat | 1.07563 / 1.04615 |
| Maximum input-coordinate descriptive split R-hat | 5.33901, coordinate 831 |
| Full-future ancestor evaluations | 325,853 |
| Requested future prediction frames | 83,425,422 |

Requested frames are an algorithmic work counter, not a measured count of
completed predictions or a CPU deadline. No input coordinate is constant in
**every** chain, but coordinate 831 changes only once in each of three chains
and never in the fourth. Its chain means differ substantially. Do not replace
this census with an endpoint-only movement claim. Initial uncertainty now
refreshes; some middle/late historical uncertainty still explores poorly at
this deliberately small budget. State-mean split R-hat peaks around 1.142,
which is descriptive, not an unannounced acceptance threshold or convergence
certificate. Some model indicators are constant; all six alternatives remain
in the exact Gibbs law, and constancy does not certify absent-mode recovery.

**Decision:** retain the test-local complete-future kernel as a correctness
comparator, not a qualified f512 reference or live estimator. Do not enlarge
this pilot's time/particle/draw budget to rescore it. Complete the unchanged
missing-data cost pilot before selecting the next implementation. Both long
reference point scores remain **null**, not passes. Coverage, F, worker age,
physical/live validation and production authority are unchanged.

### 36.1 Next implementation if the second context confirms the cost pattern

Implement §35's exact MH ancestor option, initially **one symmetric uniformly
forced proposal from the valid conditioned ancestor**, with no future-factor
truncation. Keep complete-future categorical AS as the default/test comparator.
Zero-weight proposals are rejected, not redrawn; invalid numerical evaluations
fail transactionally. Audit reference/proposal future evaluations, proposal and
acceptance counts, domain zeros, old input/label movement and all six-model
conditionals.

First implement two complete future evaluations per step, then consider reusing
the conditioned continuation's scalar likelihood only after exact full-path,
label and model identity controls against restart. A changed selected ancestor
or calibration model must invalidate/update it. Reuse is not permission to keep
an old Gaussian separator or to freeze old inputs. Validate finite law, full
numerical target ratios, wrong-future/proposal controls, rejection vs invalidity,
and full state/RNG rollback before sampling.

Freeze a separate short-pilot root and then the complete inherited 24+8 screen
with unchanged 32-particle/256-warmup/1,024-retained budgets and existing gates.
Different discrete paths are expected for this different invariant transition;
default/full-AS path retention remains a separate control. Only after admission
compare cost and old-history movement on the same open f512 contexts. Do not
call a cheaper valid transition better unless its observable and old-path
exploration also supports that decision. Long computational repeats and a
resolved reference still precede bounded online qualification.

## 37. Coupled calibration/history alternative — prospective finite audit

The long movement census also warrants a separate model-coupling hypothesis,
not just a faster ancestor draw. Current continuous sweeps condition the whole
path on one model and then draw the exact six-model conditional. That is
invariant, but its mixing can be poor if changing calibration requires changing
the path too. Unvisited indicators alone do not establish this diagnosis;
their true posterior mass might be tiny. Do not force occupancy or flatten the
prior to manufacture communication.

Before any continuous trial, extend the exhaustive finite oracle so the
calibration alternative is a **single initial trajectory variable**. Free
particles draw the original model prior and initial path prior. Full-future
ancestor weights then evaluate the selected prefix/model with the unchanged
reference suffix. Do not copy a fixed model tag into every suffix coordinate:
that would forbid the intended joint move. Include every model-dependent
future transition/label-prior factor; the original prior is not added twice.

Require stochastic rows, full support, reference-slot permutation and exact
joint-target invariance. Negative controls must detect using the old reference
model after selecting another model's ancestor and replacing the original model
prior with uncorrected uniform draws. This is an application of the general
non-Markovian PGAS factorization, not evidence that it will mix well here.
Only after these controls should an explicit test-local joint-root option be
considered, with new declared streams and the same short accuracy gates.
The current per-model sweep/exact Gibbs draw remains the comparator; no runtime
model, sensor-noise law, physical bound or production mode changes.

### 37.1 Finite joint-root proof completed

Implemented ordinary joint-root PG and complete-future joint-root PGAS in the
exhaustive **24-state** oracle (six alternatives × four paths). All transitions
remain reachable; row normalization, slot permutation and the original joint
target pass. Deliberately selecting another model's ancestor but using the old
reference model, and uncorrected uniform model-prior draws, both fail invariance.
Independent optimized and ASan/UBSan builds pass **1,849 checks** including the
previous MH controls. This is a concrete finite implementation, **not** a
continuous joint-root sampler or a measured solution to the long mixing issue.

### 37.2 Long baseline completed; scope of the next decision

The unchanged missing-data pilot also completes and independently reconstructs
all **256** retained states, **1,026** original inputs and **506** raw labels per
state. Runtime **445.713234617 s**; root **12824508366980800594**; initial-input
changes across all scans **42 / 28 / 37 / 43**, within retained rows **35 / 23 /
36 / 30**. Maximum input-coordinate split R-hat is **2.23307** (coordinate 233),
state-mean maximum **1.04692**. Initial coordinates have split R-hat **1.02947 /
1.09710**. Requested future frames **83,405,506** and ancestor evaluations
**325,759**. No input coordinate is frozen in every chain, but these 64-draw
chains do not establish convergence or a resolved reference.

The two contexts are already-open variants of the same old truth seed, not
two new coverage trials. In both pilots, models 1/3/5 receive no retained draws,
but their mean exact conditional probabilities are only about **4e-9–1.5e-6**
on the visited paths. That is not proof of a model-mixing defect, nor proof
that other important regions are absent. Keep the joint-root candidate as a
separate hypothesis, not a demand to force all six occupancy counts positive.

**Next priority:** implement/admit §36.1's explicit exact MH-AS cost option,
then compare actual old-path and observable exploration at the same declared
long budgets. If coupling remains material, use the now-verified joint-root
factorization as a separate candidate rather than flattening model priors,
reusing stale evidence or revisiting rejected generic slice/AIS recipes.
The complete-future kernel remains the correctness baseline. Full long-history
computational repeats, independent reference resolution, coverage and online
age/50 ms availability remain unqualified. Production and F remain untouched.

Source snapshots, all three short admission screens, every retained long row,
independent reconstruction/movement reports, compiler commands and both
pre-sampling compatibility failures are indexed by
`docs/testing-baselines/hardware/fusion-wide-history-pg-report-2026-10-21-01.json`
and the matching verified archives. All **18 focused CTests** pass after the
finite joint-root extension. No full-repository verification or live test is
claimed.

## 38. Exact MH ancestor option — implementation and prospective admission

Started the next authorized batch after the completed long baseline. Added
an explicit test-only `--mh-ancestor` option requiring `--ancestor-sampling`.
One uniformly forced proposal starts from the valid conditioned ancestor;
the original complete future ratio defines both target weights. Symmetry
cancels the proposal ratio. No partial-future approximation or scalar-cache
shortcut is used. Zero-weight/outside-domain proposals are rejected without
redrawing; numerical invalidity rolls back the whole state/RNG/audit. Categorical
full-future AS and ordinary PG remain the defaults/comparators, unchanged.

Tests compare the helper's proposal, target ratio, RNG and work counts to an
independent calculation, reject NaN/invalid callbacks transactionally and check
zero-weight/domain branches. Both f512 profiles run an eight-particle MH scan,
checking **every** evaluated complete future against original-law full restart,
bitwise; at most two future evaluations per ancestor step, not eight. The
existing 128 paired default scans and four original long plumbing scans remain.
Independent Release/sanitizer admission precedes all new scientific draws.

Frozen prospective recipe:

1. Same-binary default/categorical pilot control, inherited original root and
   exact sampled-path retention (no new-method score from this control).
2. Fixed h1-f16 MH pilot: original 32 particles, four dispersed chains,
   256 warmup / 1,024 retained scans, unchanged 0.25 SD / 0.05 CDF gates.
   Root = little-endian first eight SHA256 bytes of
   `hexapod-wide-mh-as-short-v1:20261021:pilot`. No seed search or retry.
3. Only if that passes, full inherited 24+8 MH screen with root suffix equal
   to each original request key. Audit all sampling/data stream reservations
   before execution. New trajectories are not expected to match categorical AS;
   independently reconstruct and score them instead.
4. Require the complete same-binary categorical control screen to retain old
   paths/gates before long admission. Keep all failure slots in their reports.
5. Only after admission compare the same two open f512 contexts at the existing
   four-particle/four-chain/16+64 budget and 900-second per-request limit. Fresh
   roots use `hexapod-wide-mh-as-long-cost-pilot-v1:20261021:PROFILE`, with the
   established profile strings. This is cost/movement comparison, not a
   qualified posterior reference. Evaluate cost **and** historical/observable
   movement; do not choose on runtime/acceptance alone.

The runner now checks MH proposal/acceptance/evaluation identities independently
and verifies command root/particle/warmup/draw metadata. No online worker,
production law, physical work, bounds, priors, held-out data or gates change.

### 38.1 Admission progress

Independent Release and ASan/UBSan builds pass **3,205 checks**, preserving all
128 paired default scans and both new f512 MH full-restart audits. All 18 focused
CTests pass. The same-binary categorical pilot retains every old sampled path.
The new fixed MH pilot passes: maximum mean error **0.09376298 SD**, both CDF
limits **0.03369140625**, **4,096** retained states independently reconstructed.
Runtime **24.00026833 s** versus about 69–71 s for categorical pilots (offline
descriptive timing, not realtime qualification). Initial inputs change in
**927 / 897 / 926 / 935** of 1,280 scans/chain: less often than categorical AS,
so lower runtime alone does not select this method. The full MH and default
control screens follow automatically under the declared gates.

During audit, the inherited screen request's redundant `root` annotation was
found to retain its old categorical value after creating the new MH command.
The frozen **command**, stream-reservation audit and independently checked raw
output all use the correct newly declared MH root. No sampling seed or command
is changed. Keep the original manifests untouched and add a root-annotation
audit sidecar; future manifests canonicalize the annotation from the command.
The waiting long controller was superseded **before any long sampling**, with
its original script/manifest/outcome retained. This bookkeeping repair is not
a numerical retry or permission to omit a failed short request.

### 38.2 Complete screen and long cost result

The complete MH screen passes **24/24 accuracy + 8/8 computational diagnostics**:
worst mean **0.09641619 reference SD**, both CDF limits **0.046630859375**.
All **131,072** retained records are independently reconstructed. The separate
complete categorical control retains every old sampled path, with its original
gates green. All 32 new method roots match their declared SHA256 law, frozen
commands and raw output; the inherited redundant annotations remain recorded
in immutable audit sidecars rather than overwriting manifests.

Both same-budget long MH pilots complete, preserving all original coordinates,
labels and model priors. These use fresh method streams, so diagnostics below
are not paired estimates of statistical superiority.

| Diagnostic | Drift | Missing |
| --- | --- | --- |
| MH runtime / categorical runtime | 228.5415 / 447.7635 s | 231.5255 / 445.7132 s |
| MH proposals / accepted ancestor changes | 81,600 / 27,354 | 81,600 / 27,537 |
| Full-future evaluations | 163,076 | 163,068 |
| Zero-weight proposals rejected without redraw | 124 | 132 |
| Outside-domain proposals rejected without redraw | 1,681 | 1,762 |
| Requested future frames | 41,753,350 | 41,752,318 |
| Initial-input changes across all 80 scans/chain | 29 / 31 / 34 / 29 | 30 / 29 / 26 / 28 |
| Maximum input split R-hat (descriptive) | 5.33977 | 3.30278 |
| Maximum state-mean split R-hat (descriptive) | 1.17032 | 1.07887 |

Each long result reconstructs all **256** retained records. The identity
`future_evaluations = 2 * proposals - zero_weight_proposals` is independently
checked. No scalar continuation cache, truncated future factor or hidden
fallback explains the reduction.

**Decision:** keep MH as an explicit test-only cost option. It roughly halves
long runtime, but does **not** resolve historical mixing or qualify a long
reference. Categorical AS remains the default/comparator; production is unchanged.
Do not promote a runtime win into a coverage or 50 ms availability claim.
The persistent local-history clue in §39 is the next implementation direction;
do not simply increase this pilot's iterations or force model occupancy.

Evidence: `docs/testing-baselines/hardware/fusion-wide-mh-as-report-2026-10-21-01.json`
and matching verified archives, including complete raw traces, both controls,
root-annotation audit and the superseded pre-long controller (zero long draws).

## 39. Local innovation bridge — new clue, derived proposal and proof foundation

### 39.1 Observation, not yet a causal verdict

On the same open drift stimulus, categorical AS's worst input coordinate is
831 (frame 415, channel 1); MH's is 832 (frame 416, channel 0). Each changes
only 0–2 times per retained chain. Near that interval the posterior fault
probabilities are:

| Raw packet | Categorical | MH |
| --- | --- | --- |
| 409 | 1.0 | 1.0 |
| 415 | 1.0 | 1.0 |
| 416 | 0.984375 | 1.0 |
| 417 | 0.015625 | 0.00390625 |

This co-location is consistent with weak internal observation plus a tightly
constrained continuation. It does not prove a corrupted mapping, require a
label to be fixed, or justify hard-coding those packets into a proposal.
The relevant general difficulty and rejuvenation motivation appear in
[Lindsten et al., particle ancestor sampling for near-degenerate models](https://arxiv.org/abs/1505.06356).
The specific proposal below is **our derived conditional-Gaussian design**,
not a claimed implementation/result from that paper.

### 39.2 Implemented mathematical proposal foundation (not sampler-connected)

For four equal-cadence process blocks in the original rank-two whitened basis,
use the temporal orthonormal vectors
`b1 = (1,-2,1,0)/sqrt(6)` and `b2 = (2,-1,-4,3)/sqrt(30)` separately on each
channel. Replace only their four projected coefficients with independent
original standard normals. Preserve the orthogonal complement. This is an
exact conditional-prior refresh, **not** additive jitter, a Gaussian posterior
fit, mixture moment matching or a new noise floor.

Both the sum and time-weighted sum of each channel's innovation increments
are preserved within this proposal. Consequently the linear error-walk endpoint
and its discrete integral stay unchanged. **The actual nonlinear yaw and full
likelihood are not declared unchanged:** those must be recomputed. Because the
proposal is reversible under the original Gaussian prior, a full selected-label
likelihood MH ratio is required; no prior term is discarded by approximation.
All six model priors and every raw label remain in the global target.

The helper and independent optimized/sanitizer test are implemented. Both pass
**8,329 checks**, including analytic original-prior covariance preservation,
orthogonality, endpoint/moment preservation, invalid-input transactionality,
wrong-additive-jitter covariance detection and **1,024 nonlinear detailed-balance
pairs**. Maximum balance error **1.43e-14**, moment error **2.67e-15**. This is
not an original-fusion likelihood test, a working bridge sampler or evidence
that the historical mixing problem is solved.

### 39.3 Next integration batch

1. Explicit test-local bridge option, default off. Admit only the supported
   equal-cadence/rank-two original process blocks; reject unsupported schedules
   rather than silently using a different prior. Keep initial innovations intact.
2. Choose sliding four-frame blocks uniformly from the declared schedule,
   independently of residuals/labels. Never select only packet 415/416 or the
   worst sampled coordinate. All original coordinates remain revisable by the
   global sweep; the bridge alone must not replace that sweep or freeze its
   preserved complement globally.
3. Apply one prior-bridge proposal to the selected full path **before** its
   terminal exact model Gibbs draw. Keep all labels fixed during this conditional
   move; calculate the complete original selected-label likelihood ratio.
   If labels are later marginalized, restore the mandatory conditional label
   redraw before output, as the earlier stale-label controls require.
4. Reuse only an identity-bound original prefix before the changed block;
   recompute all affected nonlinear state and future factors. Validate against
   full restart and the unchanged short dense oracle. Do not assume that matching
   process moments makes the nonlinear continuation or Gaussian evidence equal.
5. Zero likelihood/domain rejection is one rejected proposal, not a redraw.
   Invalid numerical/model state rolls back the entire path/RNG/audit. Output
   model probabilities, conditional Gaussian moments and likelihood must refer
   to the **post-bridge** path; no stale Gibbs diagnostic or evidence cache.
6. Audit chosen block, prior coefficient changes, proposed/accepted jumps,
   domain/invalid events, full likelihood calls and old-history/observable movement.
   Prove unchanged default paths first, then a separately seeded fixed pilot and
   full 24+8 screen at existing budgets/gates before any long comparison.
7. Compare the same f512 contexts and long budgets. Judge whether poorly explored
   history **and** relevant output diagnostics improve, not merely whether an
   internal coordinate can be perturbed. Keep old MH/categorical results frozen.

### 39.4 Integration in progress (2026-10-21)

The test-local wide kernel now has an explicit, default-off innovation bridge.
It applies one uniformly selected four-frame conditional-prior refresh to the
selected global path before terminal exact six-model Gibbs. Labels are fixed
during this move; no stale model conditional or output may survive it. Prefix
reuse starts before the changed block and recomputes the complete future;
audit tests compare full restart and the unchanged short dense oracle.

The runner admits this new method only after same-binary categorical and MH
retention controls, then a separately seeded fixed pilot and full 24+8 screen.
Declared short roots are the first eight SHA256 bytes, little-endian, of
`hexapod-wide-innovation-bridge-short-v1:20261021:KEY` (pilot key `pilot`, screen
keys inherited unchanged). Long roots use
`hexapod-wide-innovation-bridge-long-cost-pilot-v1:20261021:PROFILE`.
Budgets, original data streams and accuracy gates remain unchanged.

The first independent integration build (`wide-history-pg-validation` run 06)
compiled but a **test coverage assertion** failed: consecutive integer test
seeds produced clustered first uniforms and did not exercise every sliding
block. No scientific draws occurred. Keep that frozen source/log. The test now
uses a declared fixed, well-spread arithmetic seed sequence (not seed search)
and independently predicts the chosen block/RNG; fresh run 07 follows.
This is a concrete next step inside the current architecture, not permission
to reopen rejected global slice/AIS recipes, change noise/bounds, prune
hypotheses or activate production. Scientific results will be recorded below.

Independent run 07 passes **10,150 checks in Release and ASan/UBSan**, including
the unchanged 128 same-stream scans, all six original-model dense comparisons,
post-bridge six-model/output checks, complete long continuation audits, domain
zero/no-redraw controls and whole-scan unsupported-shape rollback. All 19 focused
CTests pass; the runner's 17 corruption/metadata controls also pass. The fixed
admission controller now starts the same-binary controls and new-method pilot;
it stops on any failed gate rather than rerunning a root or extending budgets.

### 39.5 Fixed pilot and prospective long interpretation

Both same-binary pilots retain the previous categorical/MH paths. The fresh
bridge pilot passes: maximum mean error **0.09846962 reference SD**, both CDF
limits **0.036865234375**; all **4,096** retained states are reconstructed.
Runtime **24.35675 s**, offline/descriptive only. Accepted bridges per 1,280
scans are **1,107 / 1,086 / 1,095 / 1,086**. This shows a usable local move, not
long mixing or a justified new default. Complete short controls/screens follow.

For the long comparison, distinguish insufficient *opportunities* from a bad
proposal: export every chosen/accepted block and affected original coordinate,
not just aggregate acceptance. A single four-frame block per scan touches a
small fraction of 512 process blocks; at the fixed 80 scans/chain, many intervals
will receive few local proposals. Do not interpret high overall acceptance or a
new worst-coordinate index alone as an uncertainty qualification.

If the local proposal passes short accuracy but long history remains sticky,
the next coherent batch is an **explicit bridge sweep**, not more particles,
more retained draws or a new lucky root for this unchanged method:

1. Retain this single-move result and all failures unchanged. Keep global PGAS,
   original priors/labels, original likelihood and production unchanged.
2. Compose separately accepted prior-reversible four-frame moves across a
   declared non-overlapping tiling, with a uniformly selected offset independent
   of data/labels. Each local MH correction uses the current path, including
   previously accepted moves. Never reuse an old likelihood after acceptance.
3. Reuse only the valid original prefix before the next changed block; replay
   its complete nonlinear future. Keep full-restart/dense parity controls,
   domain-zero rejection and whole-scan transactional numerical failure.
4. Measure both per-coordinate proposal coverage and state/history movement.
   A sweep may preserve the original target yet still mix slowly through its
   moment-preserving subspace. Do not infer full mixing from coverage alone.
5. If the remaining slow directions are longer-scale process combinations,
   separately derive a multi-scale prior bridge (four equally spaced original
   frames preserve the same two moments). Prove its original-prior balance and
   full-likelihood correction first; never silently add it to the single-move
   trial or target a diagnosed packet. Wider moves can be more strongly rejected.
6. Admit each genuinely changed kernel through the same fixed short pilot,
   complete 24+8 screen, unchanged-method controls and long budgets. Keep long
   reference, independent coverage, age/50 ms and production authority separate.

These are prospective decisions, not a report that a sweep or multi-scale
sampler has been implemented or that changing the model is required.

Literature cross-check for this continuation:
[Singh, Lindsten and Moulines, Blocking Strategies and Stability of Particle
Gibbs Samplers](https://arxiv.org/abs/1509.08362) establishes stable blocked-PG
mixing under its HMM assumptions without increasing the particle count with
history length. That supports investigating blocks rather than repeatedly
increasing global sampling budgets. **Its theorem is not claimed here:** our
collapsed overlapping-exposure likelihood and derived innovation MH bridges
require their own full-target validation, and replaying full futures can still
cost quadratically. The near-degenerate-model
[ancestor rejuvenation paper](https://arxiv.org/abs/1505.06356) motivates coupled
path updates when ancestry alone is constrained; it likewise does not prove
this particular local bridge resolves our long history.

### 39.6 Complete short admission (same frozen binary)

The categorical and MH full controls both pass **32/32**; the latter is also
independently compared against the previously frozen MH paths before admitting
the bridge screen. The bridge's own screen passes **24/24 accuracy + 8/8
diagnostics**, worst mean **0.11676174 reference SD**, both CDF limits
**0.04710272043**. Every one of **131,072** retained records is reconstructed.
New-method roots stay distinct; these are not paired statistical superiority
claims or new coverage truths. No failed request was discarded or rerun.

Both fixed f512 long comparisons are admitted automatically. The supplementary
original-coordinate direction audit distinguishes what the bridge preserves
from what it refreshes. On the **previous MH baseline** (not new evidence), the
four global process sum/time-moment split R-hats are **1.0227 / 1.0143 / 1.0144 /
1.0520** (drift) and **1.0443 / 1.0284 / 1.0392 / 1.0930** (missing). The worst
sliding four-frame bridge-coefficient values are **2.1755 / 2.2467**. These are
descriptive projections, not new convergence thresholds. They justify checking
local opportunity/longer-scale correlation before blaming the bridge's preserved
global moments or forcing calibration-node occupancy. The new long result is
still required; passing short accuracy does not unblock long fusion.

### 39.7 Next sweep foundation and first long result

The unconnected sweep schedule and finite composition test are now implemented.
Independent Release/sanitizer builds pass **56,976 checks**, including full
sliding-interval coverage at f4/5/8/16/512, invalid schedule transactionality and
a **96-state** finite target with sequential conditional-prior MH then model
Gibbs. Maximum stationarity error **2.09e-17**; deliberately using the stale
pre-sweep likelihood produces **0.00285748** error. This proves neither
original-fusion integration nor sweep mixing. All **20 focused CTests** pass.

The single-move drift long run completes in **238.79575 s**, with **282/320**
accepted bridges and all 256 retained outputs reconstructed. Maximum input
split R-hat is **3.83347** at coordinate 831; maximum state-mean split R-hat is
**1.05554** (previous separate-stream MH: **5.33977 / 1.17032**). These are not
paired superiority estimates. The persistent coordinate receives only **1 / 0 /
0 / 0** proposed bridges across all 80 scans/chain; its one proposal is accepted.
This supports improving proposal opportunity before declaring the local move
ineffective. Missing-data comparison remains in progress. No new accuracy gate,
particle/draw budget or calibration occupancy target is introduced.

### 39.8 Completed single-move comparison and decision

Both original long contexts complete, with every retained input/label/moment
reconstructed and reference point scores correctly null:

| Diagnostic | Drift | Missing |
| --- | --- | --- |
| Runtime (offline seconds) | 238.79575 | 234.20983 |
| Proposed / accepted bridges | 320 / 282 | 320 / 280 |
| Bridge domain zeros (no redraw) | 0 | 1 |
| Maximum input split R-hat | 3.83347 | 2.50585 |
| Maximum state-mean split R-hat | 1.05554 | 1.10668 |
| Original coordinates frozen in every chain | 0 | 0 |

Separate-stream previous MH values were **5.33977 / 3.30278** for input maxima,
and **1.17032 / 1.07887** for state maxima. The mixed output comparison prevents
an overall superiority claim; no long reference, coverage or 50 ms qualification
follows. The independently checked roots, budgets, unchanged categorical/MH
paths, all raw traces, failed pre-scientific test coverage assertion, and the
unconnected sweep foundation are retained in
`testing-baselines/hardware/fusion-innovation-bridge-report-2026-10-21-01.json`
and verified member-indexed archives.

**Decision:** retain the single bridge as a test-only controlled comparison;
do not promote it. Proceed with the already-proved **whole-history tiling sweep**
at unchanged global particle/warmup/draw budgets. This is a changed transition
kernel, not a retry of the same experiment. It requires its own original-model
integration tests, same-binary retention controls, declared new roots, fixed
pilot/full short admission, and the same open long contexts. All original
coordinates, labels, six priors, bounds and full nonlinear correction remain.

## 40. Whole-history local bridge sweep integration (2026-10-21)

The finite/schedule foundation is now connected only to the explicit test-local
`--innovation-bridge --bridge-sweep` path. Choose one uniform data-independent
tiling offset per global scan, visit every non-overlapping four-frame block in
that tiling, and correct **each** move against the current full original
likelihood. Terminal six-model Gibbs/output happens after the complete sweep.
Domain zeros reject one local move without redraw; numerical failure restores
the whole scan/RNG/audit. No production/default/interface change.

Only a still-valid original prefix before the next changed block is reused;
all affected future nonlinear/exposure factors are re-evaluated. Prefix work is
audited separately from full-future work. Global particle/warmup/draw budgets
remain unchanged, but **the additional inner proposals/CPU work are explicit**,
not claimed to be the same cost as a single move. Whole sweeps do not freeze
their preserved complement globally: the original global PGAS sweep remains.

Fresh short roots use the first eight SHA256 bytes, little-endian, of
`hexapod-wide-innovation-bridge-sweep-short-v1:20261021:KEY`; long roots use
`hexapod-wide-innovation-bridge-sweep-long-cost-pilot-v1:20261021:PROFILE`.
The new independent build, all three prior-method retention controls, fixed
sweep pilot and full 24+8 admission precede any long draws. The three complete
control screens can run concurrently after their respective pilot controls;
**all three must pass** before the sweep screen/long comparison. No changed
root/budget on failure. Independent row validation checks every local mapping,
target-likelihood handoff, proposal count, prefix work and full-future work.
Current Release/sanitizer and scientific results will be appended here.

### 40.1 Integrated correctness admission

Fresh frozen build 08 passes **10,280 checks in Release and ASan/UBSan**,
preserving the original 128 same-stream scans. Both f512 profiles audit **every**
sweep proposal's complete continuation bitwise against a full restart (127–128
local moves per long scan). All six short original models check successive
current-likelihood handoffs, original coordinate mapping, post-sweep model
probabilities/output and prefix work. The separate 96-state stale-likelihood
negative control remains green. All **20 focused CTests**, runner **23** and
analyzer **8** metadata/corruption controls pass.

The fixed controller now runs same-binary categorical/MH/single-bridge controls,
then the separate sweep pilot, all three full control screens, the new full
screen and (only if admitted) long comparison. No scientific sweep result is
claimed by these algebra/plumbing checks.

### 40.2 Fixed sweep pilot

All three same-binary prior-method pilots preserve their previous sampled paths.
The new sweep pilot passes: maximum mean **0.09518514 reference SD**, both CDF
limits **0.03466796875**, all **4,096** retained outputs reconstructed; runtime
**24.88575 s** (offline only). Global particle/warmup/draw counts stay fixed;
per-sweep local proposal counts are exported and independently reconstructed.
The three complete retention controls now run concurrently. Full new-method
admission and long comparison still follow only after all controls pass.

An additional structural check: over all offsets the local directions span
the full process-innovation subspace orthogonal to the two conserved global
moments, not permanently isolated four-frame islands. For one channel, the
shifted integer `b1=(1,-2,1,0)` rows at every sliding start plus the final
`b2=(2,-1,-4,3)` row contain a nonzero `(T-2)`-minor (triangular unit diagonal
with final factor 3). Their rank is therefore `T-2`; orthogonality to the two
moments bounds the rank by the same number. This is **our algebraic reachability
argument**, not a mixing-rate theorem. At fixed offset the blocks are disjoint;
offset variation is necessary, and the original global kernel must still update
the two conserved moment directions. Slow long-scale diffusion can remain.

An independent same-binary f4 **mechanical replay** also passes: single move
and tiling sweep have exactly the same one local block, uniforms and normals.
All **320** warmup/retained path, label, model, model-probability, likelihood,
Gaussian-output and local-move records are bitwise identical. The intentionally
invalid sweep-without-bridge option is rejected before sampling. This reuses an
existing declared stream to check identity; it is not another accuracy/coverage
trial or extra evidence to add to the scientific screen denominator.

### 40.3 Complete sweep short admission

All three complete same-binary prior-method controls pass **32/32**, retaining
their prior sampled paths. The sweep's independent screen passes **24/24
accuracy + 8/8 diagnostics**. Worst mean **0.10489007 reference SD**, both CDF
limits **0.033447265625**; all **131,072** retained outputs are reconstructed.
No roots, budgets or gates changed. The new fixed long trials are now admitted;
the remaining question is actual old-history/output movement, not short-law
compatibility or proposal reachability alone.

### 40.4 First sweep long result and next precision direction

The drift sweep cost pilot completes in **291.16814 s**, with **35,350 / 40,715**
local proposals accepted and **31** domain-zero rejections (no redraw). Worst
input split R-hat is **1.26726** at coordinate 388; that coordinate changes
**51 / 49 / 49 / 53** times across the retained chains. The earlier single-move
worst coordinate 831 now receives **256 retained local opportunities**, with
**234** accepted, across four chains. Maximum state-mean split R-hat **1.13431**
does not improve on the previous single-move value **1.05554**. Different method
streams and 64 retained draws/chain do not support an overall superiority claim.
The opportunity bottleneck is concretely addressed; high-precision output and
long-reference qualification are still separate. Missing-data result follows.

If both profiles sustain this improvement in input movement, the next batch
should address **reference resolution/cost**, not automatically introduce more
proposal types or regrade these small cost pilots. Preserve them as recorded.
Revisit Batch A's original mean/CDF numerical-SE targets and independent
reference-check requirement; finite-sample R-hat/MCSE alone is no convergence
proof, and no f512 reference exists to supply a legitimate point-error score.

A safe first implementation direction is deterministic **parallel independent
chains**, not concurrent mutation of one chain or altered RNG scheduling:

1. Keep each chain's original role seed, model, RNG, path and audit exclusively
   owned. Share only the immutable six-model fixture/replay family.
2. Return each complete chain separately; aggregate in the original chain/row
   order so all state/moment/CDF arithmetic and sampled paths remain identical.
3. Eliminate shared mutable diagnostic counters in the test driver before
   threading; failures must invalidate the experiment, not publish partial chains.
4. Prove serial/parallel same-stream identity on all prior methods and both
   existing long contexts before describing any speedup. Record CPU load/memory
   and retain serial mode. No production worker timing claim follows.
5. Only then freeze a justified higher-resolution reference experiment (fresh
   declared streams, precision budget, diagnostic/independent-check rules) rather
   than extending the old pilot until a favourable score appears.

This is prospective, not yet implemented. Production authority, F and the 50 ms
online gate stay unchanged; parallel reference throughput is not online latency.

### 40.5 Next chain-executor foundation

Started the next batch without connecting it prematurely to fusion. The
four-chain executor foundation now passes **262,169 checks** independently in
Release, ASan/UBSan **and ThreadSanitizer**, including **262,144 bitwise toy-path
comparisons**, actual simultaneous execution, ordered collection, no-throw commit
requirements, and an injected exception at each chain position. On failure all
launched jobs finish, the original exception is retained and the output remains
unchanged. All **21 focused CTests** pass including this foundation.

This is not an original-fusion throughput result. Actual driver integration
still requires exclusively owned chain state/RNG, removal of shared diagnostic
counter mutation, immutable-family/thread-safety review, and same-stream parity
through both long contexts. Do not set a parallel-fusion qualification or
production flag from the executor-only sanitizer result.

### 40.6 Completed sweep long comparison and decision

Both same-budget f512 runs complete and independently reconstruct every
retained output. All original input coordinates, raw labels and six priors
remain; no scalar future cache or equation change is involved.

| Diagnostic | Drift | Missing |
| --- | --- | --- |
| Offline runtime (seconds) | 291.16814 | 292.07614 |
| Local proposals / accepts | 40,715 / 35,350 | 40,719 / 35,491 |
| Local domain-zero rejections (no redraw) | 31 | 39 |
| Maximum input split R-hat | 1.26726 | 1.33026 |
| Single-bridge maximum input split R-hat | 3.83347 | 2.50585 |
| Maximum state-mean split R-hat | 1.13431 | 1.07956 |
| Single-bridge maximum state-mean split R-hat | 1.05554 | 1.10668 |
| Worst current coordinate's retained changes/chain | 51 / 49 / 49 / 53 | 45 / 44 / 37 / 37 |

The previously worst single-bridge coordinates receive **80 proposals per chain**
over the 80 scans, with **68 / 75 / 68 / 75** accepted for drift and
**68 / 76 / 74 / 79** for missing. This closes the measured local-opportunity
starvation mechanism; it does not establish posterior convergence. Input
movement improves in these separate-stream cost probes, but output diagnostics
are mixed and not paired superiority estimates. Long-reference point scores
remain **null**, and the small pilot is not regraded as a precision reference.

**Decision:** retain the explicit sweep as the promising test-local reference
candidate; do not promote any fusion/default authority. Proceed to actual
independent-chain executor integration and same-stream/thread-safety validation,
then freeze a numerical reference-resolution experiment under Batch A's original
precision and independent-check rules. Additional proposal families are not the
first next lever after this improvement. Keep the serial/single-bridge/MH/
categorical comparisons and all existing gates unchanged.

Evidence is indexed by
`testing-baselines/hardware/fusion-innovation-bridge-sweep-report-2026-10-21-01.json`
and verified member-indexed source/raw/control/diagnostic archives. It includes
the 320-row f4 mechanical identity check and the unconnected executor foundation;
neither is counted as an extra scientific accuracy/coverage trial. F, hardware,
physical priors, bounds, production source and the 50 ms gate stay unchanged.

## 41. Deterministic parallel reference-chain integration (2026-10-21)

Continue from the completed sweep, without adding another inference kernel.
The explicit test-local `--parallel-chains` option owns each chain's RNG,
path, retained records and audit separately; only immutable family data are
shared. Collection and summary arithmetic stay in original chain/row order.
The driver's diagnostic counter is now thread-local. All jobs finish before an
error is propagated; no partial posterior is published. Serial remains default.

The new independent build includes eight original f512 serial/parallel scan
pairs with complete continuation oracles, plus a full f4 experiment replay.
Release, ASan/UBSan and ThreadSanitizer precede timed mechanical replays. Those
replay the existing fixed commands/roots/budgets; they are not new independent
accuracy or coverage trials. Compare **every** output field exactly except
elapsed time and explicit scheduling metadata. Revalidate original means,
covariance, CDF limits, labels and model occupancy rather than just final states.

Next admission: all prior-method fixed pilots with current-binary serial and
parallel identity, the complete sweep 24+8 screen as a mechanical replay, then
both fixed long contexts. Keep original benchmark files untouched. Measure
CPU/memory load and distinguish elapsed speedup from online worker authority.
Only after these pass should Batch A's higher-resolution reference experiment
be frozen; the original mean/CDF numerical-SE goals, independent-check rule,
F seal and 50 ms online gate remain.

### 41.1 Completed deterministic concurrency admission

The new independent build passes **10,312 checks** in Release, ASan/UBSan and
**ThreadSanitizer**, including eight original f512 serial/parallel scan pairs
and complete f4 serial/parallel experiments. All **22 focused CTests** pass.
The separate ordinary-PG mechanical replay also passes all three build modes;
that unqualified mode is not newly admitted by compatibility tests.

All four prior/candidate fixed pilots, the full 32-request sweep screen and
both long contexts replay identically. The independent **38-request** canonical
JSON audit checks types and signed zero as well as values, excluding only elapsed
time and explicit scheduling fields. This repeats original streams; it is not
38 new independent scientific or coverage trials. Every retained mean, covariance,
CDF limit, raw label, model choice/probability and original counter is unchanged.

The same-binary, same-input drift timing pair observes **289.53271 s serial**
versus **97.94065 s parallel**, about **2.96×** faster wall time. CPU work is
**289.45 / 383.39 CPU-seconds**: the faster elapsed run consumes more total CPU,
not a free speedup. Recorded cumulative child peak RSS is **196,680 / 201,048
KiB** (not an independently isolated per-request peak). This single pair is
not a performance confidence interval or online p99/50 ms qualification.
Missing-data parallel replay completes in **97.78119 s**, identically matching
the earlier serial payload; there is no fresh same-binary serial timing pair
for that profile.

**Decision:** retain the explicit test-only parallel reference option, serial
default unchanged. Original model/kernel sources are unchanged; only test-driver
ownership/scheduling and the executor dependency differ. Evidence:
`testing-baselines/hardware/fusion-parallel-chain-replay-report-2026-10-21-01.json`
and verified source/raw/typed-payload archives.

### 41.2 Reference precision clue, not a new score

The retained sweep pilots' worst CDF batch-MCSE diagnostics are **0.05745**
(drift) and **0.05212** (missing), on calibration gains. These are far above
Batch A's original **0.005** numerical-SE target; input exploration alone does
not qualify the reference.

An exploratory **read-only** calculation uses the already-exported exact
six-model conditional probabilities for calibration-gain CDFs. It verifies the
original node/gain mapping against every selected-node record and reproduces
the existing sampled-indicator batch diagnostics before comparing estimators.
No weights, priors, trajectory, frozen score or reference file is rewritten.
Gain-y inclusive diagnostics become **0.05022 / 0.04739**, versus
**0.05745 / 0.05212**. One small-probability bound becomes slightly worse.
This modest/mixed change is **not** an unblocking result, not a qualified
Rao–Blackwellized output mode and not a reason to regrade the screen. It argues
against implementing estimator reweighting as the sole next fix. Slow joint
calibration/history movement versus ordinary finite-pilot precision remains a
hypothesis to test; no forced node occupancy is justified.

## 42. Next implementation: joint model-at-root/history update

Keep the improved local sweep and deterministic chain execution as explicit
comparators. Before funding much longer reference runs, test the already
finite-proved model-at-root direction (§§37–38) on the continuous original law.
This is a prospective experiment, **not a verdict** that every remaining
numerical-SE miss is a calibration-jump defect. Do not raise output bounds,
force rare nodes, change gains, reweight frozen scores or alter production.

1. **Target audit first.** Write the original joint target as
   `pi(n,u,b) ∝ prior(n) phi(u) p_n(b) L_n(u,b) 1_Dn(u)`.
   Model `n` occurs **once at the root**, not copied into every future variable.
   Extend the finite oracle to model-dependent label priors if its existing
   joint-root case does not cover them; add a wrong-suffix-prior negative control.
2. **Explicit default-off kernel.** Each conditional-SMC particle carries its
   own root-model index, original input prefix, full labels and identity-bound
   replay state. Non-reference roots draw from the original six-node prior;
   no guaranteed/forced population quota. The conditioned reference retains its
   original root at initialization. Gaussian innovations stay standardized under
   the unchanged original model-specific mappings.
3. **Correct cross-model AS.** Evaluate a joined history under the **parent's**
   model/replay provider. Its full-future log factor is
   `log L_parent(joined) - log L_parent(prefix) + log p_parent(reference-label suffix)`.
   The common Gaussian suffix density cancels across parents; do not multiply
   the model prior a second time. Original settings have common fault probability,
   but tests must detect a missing suffix-prior term when it varies.
4. **No wrong-model cache joins.** Extend only the matching immutable provider's
   prefix. Recompute all changed nonlinear/future factors. Check every requested
   cross-model future against full restart and short dense all-six-node oracles.
   Wrong-owner/model joins must invalidate the operation, not become a convenient
   zero-weight/recovery path.
5. **Current-path downstream transitions.** Apply local bridges under the
   selected path's root model, not the old chain's model. Terminal exact model
   Gibbs can remain as an additional invariant transition. Recompute its
   conditional probabilities and Gaussian output after bridges; preserve labels
   and all original priors. Numerical invalidity rolls back whole state/RNG/audit.
6. **Controls and telemetry.** Keep disabled-option paths exactly unchanged.
   Audit proposed/root/selected model IDs, cross-model ancestor changes, full
   likelihood/prior factors, domain zeros, label/model/observable movement and
   complete-model conditional probabilities. Include original-law thread checks;
   executor-only checks are insufficient.
7. **Fixed admission.** Fresh declared method roots, unchanged short pilot and
   full 24+8 gates precede the same open f512 cost/movement budgets. Compare
   calibration CDF diagnostics **and** history/body outputs, not root-change
   counts alone. Do not choose a favourable seed, invent a long reference score,
   or reinterpret repeated replays as new coverage evidence.
8. **Decision.** If this does not improve effective precision per CPU cost without
   regressions, retain the current sweep and freeze an honest higher-resolution
   reference budget instead. If promising, independently resolve/reference-check
   its outputs under Batch A before any online/control authority. F, hardware,
   production defaults and the 50 ms gate stay separate.

### 42.1 Implementation and target audit (completed, 2026-10-21)

The independent finite oracle now explicitly retains two raw labels with
model-dependent fault probabilities. Exhaustive categorical and MH ancestor
transitions preserve the original joint law, including reference-slot
permutations; deliberately omitting the suffix label prior or duplicating the
root prior fails invariance. Together with the established controls it passes
**38,911 checks**. This is a correctness result, not numerical convergence.

The continuous default-off `--joint-root` implementation carries model ownership
through roots, resampling, cross-model futures and selected-path bridges. Root
proposals use original priors without population quotas. Every audited future
matches full restart; short cases additionally match independent dense all-six
node calculations. Existing disabled paths preserve same-stream output. The
expanded driver contracts pass **19,355 checks**, including eight joint-root
f512 serial/parallel scan pairs and wrong-owner rejection, in independent
frozen Release, ASan/UBSan and ThreadSanitizer builds. All **25 focused CTests**
pass including the subsequent diagnostic/budget-runner contracts.

The new runner freezes fresh method streams, unchanged short budgets and all
control dependencies. First admit all four existing method pilots mechanically,
then the joint-root pilot, full sweep compatibility screen and the joint-root
24+8 screen. Long drift/missing cost probes are conditional on the full short
screen passing. Record every attempted slot, including gate misses; no retries,
seed search, changed denominators, forced model occupancy or fabricated long
reference scores. Production source, F, physical work and the 50 ms gate remain
unchanged.

### 42.2 Read-only precision-budget audit (before joint-root outcomes)

The existing long sweep probes retain **256 rows**, not a resolved reference.
For gain-y's inclusive CDF, their estimates are **0.5000 / 0.265625**
(drift/missing). An IID Bernoulli comparator at those probabilities has SE
**0.03125 / 0.02760** at 256 rows. At the observed per-draw variance, the
**0.005** target corresponds to **10,000 / 7,803 effective rows**, not 256.
These are functional sample-size calculations, not a lower bound for every
possible variance-reduction algorithm or proof of stationarity.

The actual batch-MCSE diagnostics **0.05745 / 0.05212** correspond to about
**75.8 / 71.8 effective rows** under that diagnostic's assumptions. Naively
scaling unchanged efficiency would suggest roughly **132× / 109×** the current
work. That extrapolation is **not an admitted run budget**, convergence
certificate or justification to extend a pilot until a desirable result appears;
the observed chain nonstationarity can invalidate it. No new samples, old scores,
priors, gates or control decisions are changed by this arithmetic.

Judge the joint-root cost probes on movement and precision **per CPU cost**,
not whether 256 retained rows suddenly meet a reference-resolution goal. The
next actual reference study still requires a frozen budget, all declared probes,
and an algorithmically independent check under Batch A. The audit script/raw
hashes and pre-outcome result are preserved with this batch's evidence.

### 42.3 Completed fixed admission and decision

All four prior-method same-binary pilots and the complete 32-request sweep
compatibility screen preserve the entire original typed payload (including
signed zero), excluding only elapsed/scheduling metadata. These are mechanical
replays, not new independent accuracy or coverage trials.

The new joint-root pilot and full **24/24 + 8/8** screen pass: pilot mean/CDF
errors **0.061395 SD / 0.0297852**; full worst **0.075737 SD / 0.0336914**.
All **131,072** retained full-screen outputs are independently reconstructed.
No input, label, prior, old score or gate changes.

| Same-budget f512 diagnostic | Drift | Missing |
| --- | --- | --- |
| Joint-root elapsed seconds (four parallel chains) | 96.84776 | 98.57328 |
| Child CPU seconds | 382.16 | 392.66 |
| Worst calibration CDF batch-MCSE | 0.05779 | 0.05788 |
| Previous sweep comparator | 0.05745 | 0.05212 |
| Maximum original-input classical split R-hat | 1.78576 | 1.42566 |
| Maximum state-mean classical split R-hat | 1.13256 | 1.16746 |
| Cross-model full-future evaluations | 603 | 664 |
| Cross-model ancestor changes | 25 | 31 |

All six roots are proposed from their original priors; no occupancy quota is
forced. Most later ancestor evaluations have the same root after resampling;
the new factorization alone does not prove calibration/history mixing solved.
The comparisons use separate declared method streams, not paired superiority
estimates. Point scores on long contexts remain **null**.

**Decision:** retain the implementation as an explicit test-local comparator,
not a replacement for the existing sweep or production. No clear precision-per-
CPU improvement is established by these small probes. Proceed to §44's already
frozen budget-calibration rung with both methods; do not seed-search or claim
that the 0.005 reference target has passed. Evidence is indexed by
`testing-baselines/hardware/fusion-joint-root-history-report-2026-10-21-01.json`.

## 43. Reference-resolution diagnostics continuation (2026-10-21)

Start Batch A's missing rank/folded and functional-ESS audit alongside the
joint-root admission, without introducing another sampling method. The new
read-only auditor validates complete exports, then examines all original input
coordinates/raw labels, all six model indicators/conditional probabilities,
likelihood, state means and both scored CDF limits. It creates separate reports:
no frozen reference, score, prior, bound or gate is replaced.

The implementation follows the pooled average-tie/Blom rank and median-folding
definitions in [Vehtari et al. (2021)](https://arxiv.org/abs/1903.08008), alongside
an explicitly named paired Geyer initial-positive/monotone ESS estimator. It
does not claim bitwise parity with Stan's improved last unpaired-even correction.
Its **312 contract checks** include zero-padded FFT versus direct convolution,
independent defining-sum ESS calculations, tied atoms, scale mismatch, disagreeing
constant chains, rank invariance and invalid-input rejection. No new external
Python dependency is required. Constant/undefined diagnostics stay null and
unqualified; no claim of unvisited-mode recovery follows.

Next apply it to the complete already-open sweep and (if admitted) joint-root
long results, record numerical-SE/cost alongside between-chain/scale warnings,
and freeze the actual reference-resolution experiment only after that evidence.
The auditor is **not an independent inference mechanism** and cannot by itself
satisfy Batch A's independent-reference condition. It neither opens F nor grants
online/control authority.

### 43.1 Applied diagnostics, without retrospective regrading

All **1,596 / 1,590 probes** (drift/missing) are audited for the existing sweep
and joint-root cost probes. The largest finite rank/folded diagnostic is
**2.693 / 2.349** on sweep fault labels, versus **1.582 / 2.078** on the
joint-root probes (initial input / fault label). There are **329 / 343** and
**337 / 341** constant-or-undefined combined diagnostics respectively; these
are explicitly not convergence passes or proof of unvisited-mode recovery.
No method is qualified from these small separate-stream probes, and no
frozen classical diagnostic or old score is overwritten. The new reports
identify both history/label movement and finite-sample precision as continuing
issues, rather than declaring calibration root changes alone a fix.

## 44. Fixed reference budget-calibration rung (completed, 2026-10-21)

After joint-root admission completes, start the next batch without waiting for
another user message. The pilot and full **24/24 + 8/8** screens have now passed
(worst mean **0.075737 SD**, CDF **0.0336914**, 131,072 retained rows checked).
All prior-method controls preserve their original complete payloads. Long cost
probes still have only 256 retained rows and cannot establish the requested
reference resolution.

Freeze **four** new requests before any new draws: existing sweep and
joint-root/sweep, each on the two already-open f512 profiles. For every request:

- Original four particles, six priors, complete inputs/labels and four dispersed
  chain starts are unchanged; chains own their RNG/path and run in parallel.
- Use **64 warmup + 256 retained draws per chain** (1,024 retained rows), a
  separate declared root domain, and the existing **900 s** request ceiling.
- Run requests sequentially and record CPU and elapsed cost separately, with
  complete source/tool/input hashes and inter-role separation.
- Validate complete original exports; add the separate rank/folded and
  functional-ESS audit for all coordinates, raw labels and scored functions.
- Keep long-reference point scores null. Retain the **0.005** CDF numerical-SE
  target and original short gates, but do not assume this rung will meet them.
- Exactly four attempted slots, no reruns, automatic extensions, seed search,
  favorable-chain selection or new truth histories. Preserve failures and
  timeouts as failures. No F or physical work is opened.

This is a **budget-calibration comparison**, not an admitted resolved reference
or algorithmically independent check. Assess whether additional work improves
the scored functionals and history diagnostics at the observed CPU cost. The
new streams are independent computational replicates of the same stimuli,
not independent truth/coverage experiments. If the precision goal still fails,
record unresolved; do not raise budgets mid-run or promote the method. Actual
reference qualification continues to require Batch A's independent mechanism
and all original downstream online/runtime gates.

### 44.1 Completed results and next decision

All four slots complete without retry, budget extension or changed inputs;
**4,096** retained full outputs are independently reconstructed. No long point
score or reference qualification is manufactured.

| Method / profile | Wall seconds | Child CPU seconds | Original batch CDF MCSE | Separate functional CDF MCSE |
| --- | ---: | ---: | ---: | ---: |
| Sweep / drift | 413.78 | 1,642.89 | 0.02860 | 0.03017 |
| Sweep / missing | 393.19 | 1,545.63 | 0.02910 | 0.03194 |
| Joint-root / drift | 410.70 | 1,620.63 | 0.02841 | 0.03309 |
| Joint-root / missing | 402.22 | 1,586.81 | 0.02954 | 0.03193 |

The roughly halved original batch-MCSE with fourfold retained work is consistent
with ordinary sample-resolution cost, not proof of stationarity or a permanent
integration barrier. The **0.005** goal still fails. New rank diagnostics remain
descriptive: maximum input diagnostics are **1.091 / 1.074** (sweep) and
**1.223 / 1.193** (joint-root); label maxima **1.174 / 1.186** and
**1.115 / 1.149**. Undefined/constant probes remain explicitly unqualified.
No clear joint-root precision-per-CPU advantage is established; retain the
existing sweep baseline and the optional comparator.

A read-only audit of the global sum/time process directions preserved by local
bridges finds finite rank diagnostics about **0.999–1.031** in this rung, versus
initial-coordinate maxima above. That does not support adding another global
Gaussian proposal just because those directions are locally preserved. Likewise,
fresh-motion/auxiliary-label updates are **not a new untried direction**: the
2026-10-17 campaign already implements them and records sticky augmented-only
f64 results. Do not repeat those experiments under a new name.

**Next:** reduce demonstrably duplicate exact likelihood work before allocating
an unrestricted longer reference. Keep the 900 s per-request ceiling, original
precision goals, independent-check requirement and production/F boundaries.
Evidence: `testing-baselines/hardware/fusion-reference-resolution-rung-report-2026-10-21-01.json`.

## 45. Exact complete-path likelihood memoization (completed; explicit opt-in)

This is a throughput change, **not a new inference target or transition**.
MH ancestor sampling evaluates the complete reference join and one candidate.
After the selected ancestor is propagated with the original reference suffix,
the next stage's complete reference join is the same full path as one just
evaluated. Reusing that exact complete target is valid only with the complete
identity, never a scalar shortcut based on prefix time, old root, weight or
apparently unchanged contact/label history.

1. Add a scan-local, two-entry memo bound to the immutable six-model/fixture
   family. Key every entry by root model, **bit-exact complete original input
   vector**, complete ordered raw IDs and every label value. Signed zero,
   changed root, changed ID, changed suffix or owner mismatch must not alias.
2. Seed only the fully recomputed checked initial target, not a merely
   tolerance-accepted caller-provided log likelihood. Store valid full-target
   values or exact outside-domain results; never cache numerical invalidity.
3. Keep all original requested-evaluation counters and RNG decisions unchanged.
   Add separate memo-hit/miss and **executed** future-work counters. No changed
   Gaussian boundary or model cache may be reused. Invalidity rolls state/RNG/
   audit back exactly as before.
4. In audit mode, compare every hit and miss against a complete independent
   restart, including cross-model roots and both f512 contexts. Exercise stale
   suffixes, labels beyond bit 64, signed zero, owner changes, failed insertions
   and eviction. Memoization must be explicit/default-off until admitted.
5. Prove same-stream identity across all old/candidate pilot paths, the full
   short screen and both long contexts. Compare the full typed payload except
   elapsed time and explicitly added execution-work metadata; no new accuracy
   or coverage trial is claimed from mechanical replays.
6. Measure wall/CPU cost and actually executed work on identical binaries and
   streams. If useful, retain it as an exact offline optimization before a
   separately frozen resolution budget. If identity fails, reject it; do not
   loosen oracle tolerances or use a changed trajectory to claim a speedup.

This is not the previously rejected truncated/scalar future cache. No future
likelihood is omitted from the MH target, no resampling probability changes,
and no physical/online authority follows from faster reference evaluation.

### 45.1 Foundation and bounded integration

The two-entry helper passes **9,250** independent checks in Release,
ASan/UBSan and ThreadSanitizer builds, including IDs/labels beyond 64,
signed-zero/one-bit inputs, stale owners/suffixes, conflicting insertions,
OutsideDomain, invalid values, LRU eviction and concurrent private caches.
The MH-only integration is explicit `--full-path-memo`, default off. It seeds
the freshly recomputed checked initial target, not a caller's accepted rounding
error; complete-target misses still use the unchanged validated prefix provider.
Terminal all-six Gibbs and original-input bridge updates are not memoized.

Original logical counters remain unchanged. New hit/miss counts measure exact
future-call reuse. The exported `executed_future_frames` sums the full suffix
**budget** of calls actually made; it is an upper bound if an OutsideDomain
check returns early, not a measured count of every internal frame operation.
No gain is inferred from that counter alone: same-binary CPU/wall measurements
and full typed output comparisons are required. Full-restart audit overhead is
not included in this suffix budget.

The independent frozen build 11 passes **19,567** integrated checks in Release,
ASan/UBSan and ThreadSanitizer, including **16** original f512 uncached-serial /
memoized-parallel scan pairs, cross-model restart checks and invalid-transaction
controls. Complete typed f4 cached/uncached experiments also match in all three
build modes. The bounded mechanical campaign completes below, with unchanged
streams/budgets across five compatibility pilots, both 32-request short screens
and four existing long contexts. Its outcomes and actual timing are a separate
decision; no promotion or longer sampling budget follows from helper tests alone.

### 45.2 Completed mechanical and timing decision

All **73** frozen requests pass full typed-payload comparison, with **283,648**
retained rows reconstructed: five compatibility pilots, the complete 32-request
sweep and joint-root screens, and four existing f512 cost streams. One non-MH
pilot receives an uncached compatibility check; the other **72** also receive
cached/uncached same-binary comparisons. Only elapsed/scheduling fields and the
explicitly validated new execution metadata are excluded. Original samples,
model probabilities, raw labels, Gaussian outputs, both CDFs and logical counters
are unchanged. These are **zero new independent accuracy/coverage trials**.
All **27** scoped pre-timing CTests pass (60.54 s).

| Existing f512 stream | Uncached / cached elapsed s | Uncached / cached CPU s | CPU speedup |
| --- | ---: | ---: | ---: |
| Sweep / drift | 99.24 / 59.87 | 390.02 / 237.61 | 1.641× |
| Sweep / missing | 101.67 / 61.08 | 399.25 / 241.20 | 1.655× |
| Joint-root / drift | 97.34 / 60.98 | 386.83 / 240.85 | 1.606× |
| Joint-root / missing | 99.98 / 62.25 | 394.13 / 241.31 | 1.633× |

The cache avoids about **50.0%** of the full suffix-call frame budget; measured
total CPU work falls about **38–40%** on these four streams. The short sweep
screen benefits less: **451.94 → 430.61 CPU-s** across its 32 cases. Report CPU
and driver elapsed time, not the outer timer that includes parent JSON parsing /
validation. These are fixed single pairs, not performance confidence intervals,
online p99 or 50 ms worker qualification.

**Decision: keep as an explicit offline optimization, default off.** Do not
regrade reference precision, extend sampling budgets or promote production:
identical samples have identical numerical uncertainty. The **0.005** goal,
independent-reference requirement and F boundary remain unchanged. Source,
controls and full raw exports are retained under
[the full-path memo report](testing-baselines/hardware/fusion-full-path-memo-report-2026-10-21-01.json)
(SHA-256 `eda4e2bc10f4a3c222d63bcad9ec5531c7863bd39a23ebc1ab6e7f02ae00bc5a`).

## 46. Next reference direction: separately normalized conditional models

This is a **prospective test-local alternative**, not a claim that §44 proved
a discrete-mode barrier. Cost remains an observed problem; the modest/mixed
conditional-probability estimator improvement in §41.2 is not enough. Complete
§45's mechanical/timing decision before admitting any new numerical campaign.

The alternative is to sample each original node's conditional posterior and
estimate **relative normalizing constants** by reverse-logistic/extended bridge
equations. Computational allocation to six conditional targets is not uniform
posterior weighting or forced occupancy of the original joint chain. Original
node priors must reappear exactly once when forming the final posterior.
The generic bridge tutorial was already cited in 2026-10-17 work; this specific
six-conditional normalization experiment is not recorded as implemented there.

### 46.1 Literature, applicability and limits

[Shirts and Chodera (2008)](https://arxiv.org/abs/0801.1426) derive multistate
normalizer-ratio equations from cross-evaluations under different unnormalized
densities. This suggests a way to estimate node weights without requiring a
single joint trajectory to switch nodes sufficiently often. It is an inference
about applicability here, not a promised variance reduction. Overlap and
adequate within-target exploration remain necessary; asymptotic optimality is
not a finite-sample convergence certificate.

[Doss and Tan (2014)](https://doi.org/10.1111/rssb.12049) treat Markov-chain
normalizer estimation and its more involved uncertainty. Do not replace actual
sample counts with ESS pseudo-counts in the ordinary reverse-logistic equations;
generalized allocation weights require the matching derivation.
[Roy, Tan and Flegal](https://arxiv.org/abs/1509.06310) provide batch-means
uncertainty for multiple-chain estimators under stated convergence/moment
conditions. An IID MBAR error bar is not adequate for these correlated paths.

A read-only audit of the four completed §44 exports finds the two commonly
sampled nodes 2 and 4 assign each other conditional mass roughly **0.22 / 0.09**
on their respective sampled subsets. This is descriptive overlap, **not a
transition matrix, certified overlap bound or normalizer estimate**. Nodes
1/3/5 have zero sampled counts in this rung but small positive mean conditional
mass; that does not remove them. The existing mixture-chain subsequences are
not six newly independent conditional runs and must not be presented as such.

### 46.2 Foundation before a continuous campaign

Use one common original-coordinate base measure:

```text
q_n(u,b) = phi(u) p_n(b) L_n(u,b) 1_Dn(u)
Z_n      = sum_b integral q_n(u,b) du
eta_n    = log(Z_n / Z_0), eta_0 = 0
P(origin=n | u,b,eta)
         = N_n exp(log q_n(u,b) - eta_n)
           / sum_k N_k exp(log q_k(u,b) - eta_k)
posterior_node_mass_n
         = original_prior_n exp(eta_n)
           / sum_k original_prior_k exp(eta_k)
```

`N_n` is the actual number of retained rows from conditional target n, not its
original prior, sampled joint-chain occupancy quota or an ESS estimate. The
common `phi(u)` cancels only from the conditional classification equations;
the Gaussian measure remains in each sampled target. The normalization solver
does not take original model priors as density inputs.

1. Implement a test-only log-domain six-density ratio solver with an explicit
   gauge, original integer sample counts, bounded numerical iterations and
   transactional failure. Every source row must have a finite density under
   its originating target; exact domain zeros remain zero and numerical
   invalidity invalidates the entire request.
2. Use finite enumerated conditional distributions with exactly known
   normalizers, unequal allocations and unequal original node priors. Verify
   ratios, mixture means and both CDF limits. Add wrong-count, doubled-prior,
   dropped-node, disconnected-support and falsely reported IID-precision
   controls. Row/node permutation and additive log-density scale changes must
   preserve the result within declared numerical tolerances.
3. Reject singular/unresolved normalization or disconnected/poorly represented
   support; never merge/remove nodes or fill in a missing ratio with a prior.
   Record conditioning, score residual, iterations and all cross-density
   statuses. A numerical solver residual is not an uncertainty bound.
4. Only after that foundation passes, add an explicit fixed-node **conditional
   target** option to the test-local trajectory sampler, with finite-state
   invariance and dense/full-replay checks. Do not merely suppress the terminal
   Gibbs draw while continuing to claim the joint mixture target. Preserve
   all original Gaussian coordinates, labels, priors and physical indicators.
5. Export every retained path's all-six `log L_n + log p_n(labels)` terms,
   excluding the separately applied root prior. The common standardized
   Gaussian density cancels in cross-target ratios, not in the mathematical
   target definition. Include domain/invalid status rather than encoding
   negative infinity as an ordinary finite JSON number.
6. Freeze a short component-oracle screen and bounded two-context cost pilot
   with fresh separated computational roles before draws. Record all six
   conditional targets, within-chain exploration, cross-density overlap and
   chain-aware uncertainty of the final normalizer ratios/CDFs. No adaptive
   reruns, dropped nodes, new truth or F opening.

### 46.3 Admission and stop rules

Original **0.25 SD / 0.05** short gates, **0.005** reference numerical-SE target,
per-request ceiling and all downstream online gates stay unchanged. Compare
precision per CPU with the memoized existing sweep, not only point estimates
or apparent node balance. Keep long point scores null until qualification.

This normalization mechanism is distinct from counting a joint chain's node
occupancy, but a reused conditional-SMC trajectory kernel is **not by itself a
fully independent reference implementation**. Batch A's independent-mechanism
cross-check remains required. If overlap, within-node exploration or honest
uncertainty fails, retain the failure and stop this candidate; do not declare
the original posterior reweighted into agreement. Production and F remain
unchanged throughout.

### 46.4 Implemented finite foundation, not continuous admission

The test-local C++ log-domain normalizer now passes **715 checks** independently
in Release, ASan/UBSan and ThreadSanitizer. Thirty finite conditional tables
exercise known ratios, unequal sample allocations, non-uniform original priors,
direct mixture means and **both** CDF limits. Additional controls cover row/node
permutations, common row offsets, large per-column scales, repeated data,
incorrect equal-count equations, doubled priors, missing nodes, exact support
disconnection and effectively unresolved overlap. No new observations/draws
or original-model measurements are generated by these algebra controls.

Two numerical traps were corrected before freezing this foundation: a loss
can round flat before its score/parameter update converges, and a near-separated
classifier can have a tiny score without resolved ratios. Convergence now
requires both score and Newton log-ratio-step tolerances, with explicit relative
and per-row-information Cholesky-pivot guards. Defaults are **100** iterations,
**32** backtracks, score **1e-11**, log-ratio step **1e-9**, relative pivot
**1e-14** and information pivot **1e-12**. These are numerical solve/withholding
settings, **not** posterior-mass pruning or confidence gates. All six targets
remain in every score/Hessian; any unresolved target withholds the whole result.

Log-ratio scale initialization uses shared-support rows only to condition the
numerical solve, not to estimate a ratio or choose a subset of models. Every
row remains in the final equations. Original sample counts are derived from
row origins; no ESS pseudo-count input exists. Original priors are applied in
a separate mass-assembly function exactly once. Numerical failure publishes
no partial ratios. The foundation does **not** estimate Markov-chain uncertainty.
Step 46.2(4)'s trajectory adapter is implemented below; its campaign export /
normalizer integration and steps 46.2(5)–(6)'s numerical admission remain open.
Finite numerical correctness is not a continuous reference, mixing or deadline
qualification. Frozen source/build evidence is retained separately from §45.
Evidence: `testing-baselines/hardware/fusion-conditional-normalizer-foundation-report-2026-10-21-01.json`
(SHA-256 `5208ee6704c5a71c93075d2d39527b4e26e845497ee769f807171f6936fd97a2`).

### 46.5 Conditional-model adapter (implemented and contract-validated)

The next test-only adapter reuses the existing within-model conditional-SMC /
bridge transition without changing the frozen joint kernel. Its target is
explicitly `pi_m(u,b)` for one requested original model m. It retains the old
terminal model draw **only as an ancillary draw that is discarded**, records
it separately, and never rewinds the RNG or carries that draw's Gaussian state
into the conditioned target. Summing its conditional probability over the
unused draw is one, so the marginal path transition remains the already-proved
within-model kernel. This is not a claim that holding m fixed samples the joint
mixture; relative normalizers and original priors are still required afterward.

All six pointwise `log L_n + log p_n(labels)` kernels and their conditional
Gaussian outputs are rebuilt under the matching immutable provider. Original
root priors are excluded here. Prior-zero and OutsideDomain are distinct exact
zero-density statuses; numerical invalidity rolls the complete state/RNG/audit
back. No guessed ratio or auxiliary-model covariance is published.

Independent Release, ASan/UBSan and ThreadSanitizer builds pass **3,181 checks**
each: **96** short same-stream comparisons against the underlying path
transition, all-six full-replay/output checks, invalid-state rollback and two
f512 original-representation plumbing cases. The unused terminal draw differs
from the conditioned model in **84** short cases, so wrong-model covariance
reuse is not hidden by an accidentally identical draw. The frozen original
joint kernel and model/prefix providers are unchanged.

Builds waited until §45's timing campaign finished, avoiding measurement
contamination. All **29** expanded focused CTests passed (61.14 s) at this
adapter-only checkpoint. The next subsection implements the driver/estimator;
neither checkpoint by itself qualifies long-model accuracy, mixing or confidence.
Evidence is retained under
[the fixed-node adapter report](testing-baselines/hardware/fusion-fixed-node-history-pg-report-2026-10-21-01.json)
(SHA-256 `b7a650ec81c22c9a393c67424006a5d44f42fe3f0290ca8690adc1a732bdc72f`).

### 46.6 Conditional reference integration and correlated uncertainty (2026-10-21)

**Implemented, test-only; no production promotion.** The separate driver now
owns four chains for each of all six original conditional targets. Allocation
is a computation design, not a posterior model quota. All 24 stream roles are
explicit and separated from stimulus generation. The four initial input pairs
are predeclared `(-.5,-.5), (-.5,.5), (.5,-.5), (.5,.5)`; all process innovations
start at zero and raw labels alternate all-zero/all-one. Invalid starts fail
the request rather than trigger redraws. The existing MH1 ancestry, bridge
sweep and exact memoization run within each conditional target. The unused
terminal model draw remains ancillary, never the source of a Gaussian output.

Each retained path exports all six cross-density statuses, label prior and
likelihood separately, its entire original innovation vector, and complete
ordered raw labels. Exact prior/domain zeros use explicit status plus JSON null,
not an infinite number or a substituted prior. All six conditional means and
motion covariances come from their own immutable providers. A new no-sampling
`--verify-export` mode restarts the original equations for every exported path
under every model, then recomputes normalization, all functionals and their
joint covariance. This is an algebra/provenance replay, not a second independent
inference mechanism.

The estimator includes 171 functionals: 15 means, 120 upper-triangle second
moments, both CDF limits on all 15 axes, and six model indicators. Total state
covariance includes the own-model conditional Gaussian covariance as well as
between-path/model uncertainty. Original root priors enter once. The Python
validator independently reconstructs every weighted functional and unchanged
short score from the export; the C++ restart check also verifies the densities
and covariance against the original model. Unknown schema fields, malformed
roles/IDs, non-finite numbers, chronology errors and wrong model ownership fail.

**Same-sample uncertainty derivation.** With `P_sj` the reverse-logistic
classification probabilities, define `g_sj = 1{origin_s=j} - P_sj` on the five
non-gauge coordinates and `H = mean_s d g_s / d eta`. For functional f use
`r_s = sum_n prior_n q_n(x_s) / sum_n N_n q_n(x_s)/Z_n` and the corresponding
conditional numerator `z_s`. Common scales cancel in `T = sum z / sum r`.

```text
eta influence_s = -H^-1 g_s
D_j             = sum_s r_s (f_s - T) P_sj / sum_s r_s
T influence_s   = N r_s (f_s - T)/sum_s r_s + D * eta influence_s
Gamma_c          = a/(b-1) sum_batches (batchmean - chainmean)(...)^T
Cov(eta,T)       = sum_chains N_c Gamma_c / N^2
```

The full-vector covariance preserves score/functional cross terms from using
the **same** rows for normalization and the final estimates. Centering is
within each independently owned chain, with actual origin counts; no ESS
pseudo-counts enter the normalizer. This is our explicit estimating-equation /
delta-method implementation, informed by the multiple-Markov-chain batch-means
literature cited in §46.1, not a claim that an IID MBAR variance applies here.
It is an asymptotic numerical-SE estimate, not a finite-sample confidence bound
or convergence certificate. At least eight complete batches per chain are
required; insufficient data withholds the entire summary. Missing original
targets, repeated stream ownership, disconnected normalization and numerical
invalidity also withhold it. Constant probes still need independent exploration
checks before any qualification; zero estimated variance is not a convergence
pass.

Independent Release, ASan/UBSan and ThreadSanitizer builds each pass **37,021**
estimator assertions and **14,701** expanded adapter/functional-map assertions.
Controls include exact finite mixture means and CDF atoms, numerical derivative
checks, whole-normalizer refits after a row replacement, chain-block permutation,
transactional malformed-input rejection and fixed stationary AR(1) sequences.
Across 32 deterministic toy replicates, batch variance / analytic mean variance
is **0.814044**, versus **0.0804346** for the deliberately wrong IID calculation.
This exposes false IID precision and expected finite-batch bias; it is not
original-model coverage qualification. All **31** focused CTests pass (65.19 s).

**Admission fixed before draws:** N4, all six targets, four chains each, 64 warmup
and 256 retained draws per chain for the short pilot and existing 24+8 screen;
batch length 16. Only if every short point gate passes, run the two already-open
f512 contexts with N4, 32 warmup and 128 retained draws per chain. Each child
invocation retains the 900-second ceiling. Every export receives strict Python
validation and original-equation restart replay; all failures/timeouts stay in
the denominator. No automatic extension, seed search, new truth or F opening.
Short gates remain **0.25 SD / 0.05**, reference numerical SE remains **0.005**,
and original long point scores remain null. The new driver always reports
reference/mixing/confidence/deadline qualification false.

The fixed admission under
`/var/tmp/hexapod-conditional-reference-admission-20261021-01` is complete. The
short pilot passes (mean **0.0729717 SD**, CDF **0.0288973**); its maximum CDF
batch-SE estimate is **0.00750087**, not a reference qualification. The complete
short screen passes **24/24 accuracy cases and 8/8 computational repeats**;
worst mean **0.0736863 SD**, CDF **0.0287410**. There are **208,896** retained
rows across the pilot, screen and two long contexts; these are not that many
independent accuracy/coverage trials. Every export passes original-equation
restart and weighted-functional reconstruction. Long point-error scores stay
null.

| Long context | Driver s | Child CPU s | Maximum CDF batch SE | Functional IPS SE |
| --- | ---: | ---: | ---: | ---: |
| drift | 743.856 | 2,940.103 | 0.0295345 | 0.0292088 |
| missing | 741.691 | 2,932.057 | 0.0265718 | 0.0251654 |

Neither meets **0.005**. No new budget extension or production switch follows.
At 128 retained draws/chain, doubling batch length leaves fewer than eight
batches; the doubled-batch diagnostic is therefore **null**, not a pass.

Durable evidence:
`testing-baselines/hardware/fusion-six-conditional-reference-report-2026-10-21-01.json`
(SHA-256 `c86aaa91fdcb8634fdfc5480a387e598f8d02f7d469b7b4935f6d86a915ece15`).
All members of its **22** source/context/raw/evidence archives were physically
checksum-verified; each archive is below 95 MB. The final combined verification
and new covariance controls are indexed by
`testing-baselines/hardware/fusion-conditional-reference-continuation-summary-2026-10-21-01.json`
(SHA-256 `eb6d6aeec7b44bdf003cf7728081f7f77efecba33765d080a0b7b9b3fd370b22`).

### 46.7 Read-only exploration and uncertainty cross-check

The companion auditor keeps four independent chains **within each original
conditional target**; pooling all 24 chains into one R-hat would compare different
distributions and is invalid. It checks every original innovation coordinate,
every raw fault label, the own-model likelihood and all 15 own-model conditional
means. Constant/undefined probes remain explicitly unresolved, not assigned an
ESS or R-hat of one. Complete source/frontier/chain provenance is retained.

A separately implemented Python score/ratio calculation reconstructs joint
influence vectors for the five normalizer ratios, 15 means, both CDF limits
and six model probabilities. It must agree with the C++ batch covariance
diagonals. The audit also reports doubled-batch SE where at least eight complete
batches remain, and combines within-target functional IPS diagnostics as
independent strata, never as one common-target chain. Missing diagnostics stay
null. These are sensitivity/exploration checks, not finite-sample guarantees.

The audit plan fixes the short pilot and both long exports before looking at
their rank diagnostics. Audits and whole-payload same-stream sanitizer replays
wait until **both** long timing probes have finished. They are not new accuracy
or coverage draws. The two sanitizer driver replays compare every typed output
and RNG-derived path against the Release pilot, excluding elapsed time only.
Both whole typed-payload sanitizer replays pass, excluding elapsed time only.
All **32** focused tests at that checkpoint pass (62.74 s); the additional
weight-covariance identity test below expands this to **33** (68.02 s).

The independent influence calculation agrees with the C++ covariance diagonals
on every checked normalizer/mean/CDF/model-probability coordinate. Long CDF IPS
estimates are **0.0292088 / 0.0251654**, consistent with the batch estimates;
all 30 CDF IPS diagnostics are defined. This is still not convergence proof.
Per-model raw-label worst rank/folded R-hat reaches **1.87** (drift) / **1.74**
(missing). Each model also has hundreds of constant/undefined raw probes.
Initial-coordinate diagnostics are mostly milder, although missing model 3
has initial-coordinate R-hat **1.35 / 1.26**. No one-coordinate repair is
established by this census.

A further read-only covariance identity holds to **6.6e-16 / 2.1e-16**: fitted
model probabilities are softmax(original prior + eta), and their complete
covariance/cross-covariance must equal the corresponding softmax-Jacobian
projection of the normalizer covariance. A deliberately corrupted covariance
fails its control. For the worst `py` CDF, the linear covariance projection
onto the five normalizer directions is only **4.02% / 8.95%** of total variance.
This is an association, **not a causal variance decomposition** or proof that
normalizer error is absent. It does not support focusing solely on model weights.

For perspective only, replacing the diagnosed ESS by the actual 512 rows/model
in a deliberately **wrong IID** calculation still gives **0.01566 / 0.01553**
at that worst CDF. These are not valid SE estimates or theoretical lower bounds.
They show why merely improving autocorrelation is not an evidenced route all
the way to 0.005 at this allocation: conditional-functional sampling variance
also needs attention. This posthoc calculation generated no new draws and did
not select a favorable rerun or change any gate.

### 46.8 Repair directions after the fixed admission (not automatic retuning)

Both f512 runs complete and pass original-equation replay, but miss the
reference-precision gate. The normalizer is numerically resolved; this does
not resolve its Monte Carlo uncertainty. More balanced conditional allocation
has therefore not, by itself, solved reference precision. The present recipe
is **not admitted as a qualified reference**. Keep its exact algebra, exporter
and uncertainty diagnostics. The measured next direction is §47's bounded
fault-block variance-reduction investigation, not an automatic initial-only
MALA, generic slice rerun or larger budget.

Use the new evidence to separate these possibilities:

1. **Normalizer sensitivity / overlap:** inspect all six score directions and
   normalizer influence diagnostics, not just the small Newton score. If these
   are unresolved, keep the candidate unqualified. A possible next experiment
   is additional *computational bridge targets* between existing densities,
   with their own derivation and exact corrections; these are not new physical
   hypotheses or substitute priors. No bridge should silently delete a node.
2. **Initial-coordinate sticking within a conditional model:** if the original
   first two coordinates and downstream CDF influences are the bottleneck,
   test an explicitly Metropolis-corrected, likelihood-informed two-coordinate
   move while holding the other coordinates and raw labels fixed. This differs
   from relaunching the already-tried generic global prior pCN/elliptical
   refresh. It must use the full original target, its Gaussian prior and
   forward/reverse proposal densities; local gradient/curvature is a proposal,
   not a replacement posterior or an inverse-Hessian uncertainty estimate.
3. **Process/history sticking:** if suffix coordinates or labels dominate,
   initial-only updates are not justified. First preserve the exact path
   factorization and identify the slow block; then consider informed blocked
   conditional-SMC proposals or a corrected interweaving transition. The old
   augmented-motion-only and global slice/AIS failures remain relevant; they
   must not be renamed as new evidence or reintroduced without a specific
   measured difference.
4. **Cost without a statistical gain:** reject the present allocation/kernel
   as a reference recipe rather than automatically multiplying draws, reducing
   rare-node support, loosening 0.005 or claiming the online gate passed. Keep
   the strict exporter, exact algebra and honest uncertainty infrastructure.

Relevant primary research: [Corenflos–Finke, Particle-MALA / Particle-mGRAD](https://arxiv.org/abs/2401.14868)
combines informed proposals with conditional SMC; [Titsias–Papaspiliopoulos,
auxiliary gradient-based samplers](https://arxiv.org/abs/1610.09641) studies
Gaussian-prior-aware informed proposals. These papers motivate a direction,
not a performance prediction for this model. In particular, the marginalized
motion likelihood here is nonlocal; a Markov-state-space algorithm is **not**
a drop-in substitution. A smaller exact corrected block is a lower-risk first
test only if the recorded slow coordinates justify it.

For any selected repair: finite detailed-balance / Gaussian controls first;
independent Release + sanitizers; own-provider dense/restart and invalid/domain
transaction checks; fixed short pilot and all 24+8 gates; then bounded long
comparison with fresh separated roles. No new original-model experiment starts
merely because one SE estimate looks better. Production, F, original bounds and
all six priors remain unchanged.

## 47. Exact small fault-cavity marginalization — 2026-10-21

**Status:** finite Gaussian algebra implemented and three-mode validated.
A source-identity bound now rejects a missing owner or frontier, a seventh
model, unordered or duplicate ids, and a block id reused outside the block.
Ids above 64 are accepted. A noise-free cavity of one packet, of two
packets that share motion, and of one six-state exposure row matches
`conditionGaussian` on every fault branch, including the evidence. The
six-state row uses the trajectory rule: scale the image projection by
`(1-gain)`, then set the image-bias coordinate to **-1**. A noise-free image
of the state makes the joint covariance singular; only a roundoff-sized
negative pivot is treated as zero. A trajectory exposure also touches the
previous knot. If any older coefficient is nonzero, the six-state cavity
rejects it instead of dropping that coefficient. A separate 10-coordinate
cavity, two knots of four plus the two image biases, conditions the previous
knot as well and matches `conditionGaussian` on both fault branches. One live
`ConditionalTrajectory` predict-and-update, whose image row is nonzero on the
previous knot, matches that 10-coordinate cavity on both fault branches for
every conditional mean and covariance entry. The probability-weighted
terminal motion also matches the trajectory's published four-coordinate
posterior, which stays unqualified for control. A second live update, after
another knot prediction, still matches: the fault branches and cross
covariance from the first update are carried into the next exposure. An
outside packet fixed to its good label is conditioned first. The remaining
block then matches the joint cavity's branches with that label held fixed,
including the evidence. Each branch mean is then 15 numbers: the six
conditional motion coordinates, followed by nine fixed-path outputs. Those
nine are the last knot's yaw, its six input errors, and the two image gains,
in the same order as `conditionalMotionOutput`. They stay equal across fault
branches of one model. The conditional-motion separator's good and fault label
updates, which the wide-prefix restart applies, match the cavity means on a
two-knot state. The six motion coordinates and their covariance that
`conditionalMotionOutput` publishes also match the cavity, and the nine
fixed-path outputs do not change with the label. The first packet of the stochastic-drift fixture, for 4, 8, and 16 frames and
all six models, matches after the replay's own start and one nominal-knot
advance. The input noise on that step is nonzero
(0.02, -0.01, 0.015, 0.005, -0.02, 0.01).
On the existing six-model restart, the knot errors are
not shared: the first short scan differs by **0.07** at the third knot-error
component between model 0 and model 4. Copy each model's own restart outputs.
One `scanFixedNodeHistoryPg` sample per model (four proposals, fixed seeds)
was then restarted on the fixture's own chronology. That covers stochastic
drift at 4, 8, and 16 frames, and stochastic-drift gaps at 8 and 16 frames,
where records 7 through 12 are missing. Each model's walk uses that model's
node. At every labeled packet, both the good and fault updates match the
cavity on the full conditional mean, the full covariance, and the Gaussian
evidence. The two branch probabilities sum to one. The published six motion
coordinates and their covariance match the cavity. The other nine published
values — knot yaw, six knot errors, and two image gains — stay on that model's
path and do not change with the label. The walked state, its covariance, its
log likelihood, and all 15 published means match `replay.restart` for the
sampled label path. Missing records take the same no-update path as the
restart. This is one sampled path per model, plus the other label at each
packet given that carried path. It is not every label history, not a frozen
block selector, and not the variance-reduction forecast.
Blocks of two, three, and four packets on that chronology now match
sequential label updates. For all six models, the stochastic-drift prefixes
at 4, 8, and 16 frames are conditioned jointly. At 4 frames the block runs
from the first packet through two, three, and all four packets. At 8 and 16
frames the opening blocks are three and four packets. Later four-packet windows also match. On the 8-frame prefix, windows that
start after two and after four labeled packets match for every model, and
model 0 matches every three-packet window. On the 16-frame prefix, every
four-packet window matches for every model: the block may start at any of
the first 13 labeled packets. Each earlier packet's noise-free observation
and cross-covariance are carried through knot retirement and the later linear
predictions. Every consecutive pair has nonzero shared-motion covariance.
All label combinations match the sequential updates on the Gaussian evidence,
the full conditional mean and covariance, and the published six motion
coordinates. The other nine published values do not change with the labels.
On the 16-frame gap fixture, all six models match blocks that cross the
missing run. The blocks are frames 6 and 13; frames 6, 13, and 14; frames
6, 13, 14, and 15; frames 5, 6, 13, and 14; and frames 4, 5, 6, and 13.
The missing records stay on the restart's no-update path.
The same run also covers the negative contracts on the original restart.
For all six models, a 70-frame stochastic-drift restart through frame 64 is
followed by the packet whose sequence is 65. Both labels match the cavity on
the evidence, the full conditional mean and covariance, and the published six
motion coordinates. The source identity accepts that sequence, which is above
64, together with sequence 66 as an outside id, and rejects model 6. A finite
input in {100, 1000, 10000, 1000000} makes the 4-frame restart return
`OutsideDomain` and leaves the previous snapshot unchanged. A non-finite
input returns `Invalid`, not a domain zero, and also leaves the snapshot
unchanged. A non-finite cavity mean does not replace a previously stored
result. An advance of 60 ms and a frontier that matches no knot are both
rejected without writing the output. Publishing model 0's update with model
1's node keeps the six conditional motion coordinates and substitutes model
1's gains, so the compared publication uses the preparing node's gains.
The common block was frozen before the variance measurement. It is the latest
two raw packet ids, sorted, and every model receives that same list. On the
16-frame stochastic-drift path already used by the joint-block comparison,
the block is packets **15 and 16**. The outside labels stay at that path's
own labels. All four branch probabilities are used. The between-branch traces
of the six published motion coordinates are 2.487669237133104e-6,
2.49106981766493e-6, 2.463248056163796e-6, 2.651272339709964e-6,
1.830080899609414e-6, and 1.846863380918724e-6. The corresponding within-branch
traces are 5.960829084615079e-5, 6.050745703191621e-5, 5.953080759879486e-5,
5.978530462385606e-5, 5.857398879787769e-5, and 5.947237991818809e-5. The
frozen cost rule requires the between trace to exceed the within trace divided
by 4. Every model fails that comparison.
The practical plan's earlier admission rule is a fourfold drop in functional
variance multiplied by CPU cost, on both recorded long contexts (drift child
CPU **2,940.103 s**, CDF batch SE **0.0295345**; missing child CPU
**2,932.057 s**, CDF batch SE **0.0265718**). Adapter cost cannot be negative,
so unchanged CPU is the optimistic case. The largest between-branch share of
the six-coordinate trace is **0.0424634**. Removing that share leaves at least
**0.9575** of the variance. That is above one quarter, so the fourfold rule
fails for both contexts. This candidate stops here. Neither rule is refit to
this result.
The original-model adapter remains unconnected. The latest algebra run is
**2,738** checks, the live comparison is **1,088** checks, and the fixed-node
history run that contains these prefix comparisons is **712,455** checks.
No runtime switch, source of observations, or physical prior/bound change is
included. This is not a claim that sticky labels alone cause all of §46's CDF
variance.

### 47.1 The computational change, not a new physical model

For one original model n, fixed original nonlinear path u and every raw fault
label outside a common small set B, sum **all** `2^|B|` label explanations:

```text
q_n^B(u,b_out) = sum_bB p_n(b_out,bB) L_n(u,b_out,bB) 1_Dn(u)
Z_n^B          = Z_n
F_n^B          = sum_bB posterior(bB | u,b_out,n,data) F_n(u,b_out,bB)
```

The original Gaussian measure remains in the path target; original root priors
remain separate. No selected label is declared good/faulty or removed. All
outside labels remain revisable. A raw conditional-chain sample projected to
`(u,b_out)` has precisely this marginal conditional target. The six-target
normalizer can therefore use these **marginal densities and corresponding
mixture functionals** once the adapter and common-measure contracts pass.
Keeping the old single-branch density or replacing the mixture CDF by a
moment-matched Gaussian would be wrong.

Repeated whole-history evaluation of 16 branches under all models is costly.
At fixed u,n the remaining motion/exposure model is Gaussian. Condition on all
outside-block observations once and form the exact joint Gaussian cavity for
terminal motion and the selected **noise-free** camera observations. For each
branch, add its original good/fault noise blocks, evaluate its Gaussian evidence,
condition the motion by the small Schur solve, then sum original label-prior
weights in log space. This moves Gaussian conditioning order; it does not omit
the selected observations from the final target. Shared motion/overlapping
exposure covariance must remain in the joint cavity.

### 47.2 Implemented algebra foundation

`relative_navigation_gaussian_fault_cavity.hpp` supports 1–4 packets (2–8 camera
coordinates), six terminal-motion coordinates, dense observation/cross covariance
and per-packet good/fault 2×2 noise. It retains every branch, its exact evidence,
posterior mass and conditional Gaussian; CDF evaluation preserves the mixture
and deterministic atoms. Exact zero/one fault priors have explicitly zero-mass
branches, not numerical-error-as-zero handling. Invalid dimensions, non-finite
values, inconsistent/non-positive covariance or noise withhold the complete
result transactionally. No ridge or variance clamp changes the Gaussian law.

An independent rank-one conjugate-Gaussian oracle uses scalar posterior
precision and the determinant lemma, rather than the implementation's dense
factor/Schur solve. Across all six illustrative parameter settings and block
sizes 1–4, it checks every branch's evidence, mass, conditional motion and exact
mixture CDF. Controls detect replacing the mixture with a single Gaussian,
malformed covariance, lost atom semantics and invalid partial publication.
Independent Release, ASan/UBSan and ThreadSanitizer each pass **2,141** checks.
These are algebra controls, not original-model integration or accuracy trials.

The final combined suite passes **34/34** focused CTests (68.97 s), including
the covariance controls and new cavity foundation. Both production fusion
source hashes remain unchanged from the preceding checkpoint; there were no
physical/Pi, runtime, protocol, original gate or F changes.

Evidence:
`testing-baselines/hardware/fusion-gaussian-fault-cavity-report-2026-10-21-01.json`
(SHA-256 `68483da10436f9e13fb7771d377b9f82a103e5f6ee82a07cee72202a3d7da623`).

### 47.3 Next implementation batch and stop rules

1. Add an owner/frontier/u/model/ordered-ID-bound original Gaussian cavity
   adapter. Clone selected noise-free exposure outputs before their updates,
   retain their cross covariance through all later prediction/outside updates,
   and include the outside evidence/prior exactly. Handle delayed and missing
   records using the existing original chronology, not a new observation order
   approximation. Confirm that the remaining nine physical outputs are the
   unchanged fixed-path values, not borrowed from another model/branch.
2. The f4/f8/f16 six-model comparison covers one sampled label path per model
   and both labels at each packet. Joint blocks of up to four packets match
   every label combination on the stochastic-drift prefixes, including every
   four-packet window at 16 frames and blocks that cross the 16-frame gap.
   Ids above 64, exact domain zeros, invalid rollback, a 60 ms timestep, an
   unmatched frontier, and a borrowed model's gains are covered as negative
   contracts. Both CDF limits of the research posterior are not part of this
   match.
3. The selector is frozen as the latest two raw ids, shared by every model.
   The no-new-draw forecast on the retained 16-frame path evaluated all four
   branches. The local cost rule fails for every model. The predeclared
   fourfold variance×CPU rule also fails: the largest removable between-branch
   share is **0.0424634**, and unchanged CPU is already the optimistic case
   for both long contexts. This is not an accuracy result and not a global
   variance bound.
4. The export schema does not start. The forecast did not justify the cost.
   Keep the recorded traces. Do not enlarge the block, change either cost
   rule, flatten a prior, or treat the outside labels as known good.
5. New-method admission still requires independent safety builds, finite/dense
   equivalence, a fresh fixed short pilot and all 24+8 gates before two bounded
   long comparisons. Keep 0.005, 900 seconds, F and online 50 ms unchanged.
   If exact branches, variance reduction or cost fail, stop this candidate and
   retain the evidence; do not flatten priors or expand an adaptive mask/budget.
