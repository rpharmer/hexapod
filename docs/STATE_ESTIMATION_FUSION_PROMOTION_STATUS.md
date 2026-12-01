# State-estimation fusion: path to practical fusion

**Latest practical kernel — 2026-11-03:**
[B1–B3 progress](PRACTICAL_PROBABILISTIC_FUSION_B1_B3_PROGRESS.md#7-latest-kernel-checkpoint)
records the current C++ candidate after recovery/process corrections: 30 fresh
development cases all meet height/velocity accuracy, worst RMSE 6.435 mm /
3.914 mm/s, 100% post-startup availability, no rejected or falsely valid samples.
21/21 selected CTests pass. These trials remain separate from the prior
90-case kernel; neither is the required independent B4 qualification.
Reference comparison, broader fault/mismatch/resource checks and eventual
observation-only delivery remain pending. No production, native admission,
physical profile, F/v16 or control authority changed.

**Practical candidate and chronological replay — 2026-11-03:**
The [B1–B3 implementation record](PRACTICAL_PROBABILISTIC_FUSION_B1_B3_PROGRESS.md)
now describes an independent forward sensor generator, complete 12 s schedules,
isolated stdin-only replay and a functioning C++ current height/velocity filter.
Ninety independent development trials of the supported-noise prototype meet
height/velocity accuracy, but height coverage lower bounds remain below the
admission rule in two regimes. Subsequent process/recovery changes have a
separate fresh-seed screen; do not pool changed candidates as qualification.
Full B3/B4, runtime delivery and physical/control admission remain open.
Production, F/v16 and physical deferral are unchanged. Earlier checkpoints below
remain historical.

**Practical B1 scoring started — 2026-11-03:**
The first independent height/velocity scorer rejects exposure/current relabelling
and preserves unavailable-error, startup and coverage denominators. It supports
separate height/velocity health and correlated joint velocity regions. These
are development contracts, not a completed replay/qualification campaign:
independent generator/full schedules, tilt/displacement and resource scoring
remain pending. No candidate or physical/control source is admitted.

Final B0/B1 screen: **18/18 selected CTests pass**, including 15 contract and
21 scorer unit cases. The [progress record](testing-baselines/hardware/practical-probabilistic-b0-b1-progress-2026-11-03.json)
records exact source/artifact hashes and the remaining B1 work. All 23 B0
inventory sources still match; no full verification or physical run is claimed.

**Practical probabilistic B0 completed — 2026-11-03:**
The [contract and reuse inventory](PRACTICAL_PROBABILISTIC_FUSION_B0_INVENTORY.md)
records the executable prospective score, explicit software-only sensor profile,
23-source ledger and reduced height/planar candidate choice. 9/9 focused CTests
pass, including 15 new contract unit cases. The rebuilt legacy baseline still
has 15 mm height RMSE; its simple flow cases do not score changing current-time
velocity. B1 chronological harness/scoring is next. No estimator is qualified
or selected; production, sealed F, v16 and physical deferral remain unchanged.

**Current delivery direction — 2026-11-03:**
The user agreed to prioritize probabilistic fusion within a declared walking
envelope. The [practical probabilistic implementation plan](PRACTICAL_PROBABILISTIC_FUSION_PLAN.md)
governs the next batches: contract/inventory, replay, coupled candidate,
mismatch qualification, observation-only delivery and a separate simulation
consumer. Conservative analysis remains a diagnostic; broad consistent bounds
do not alone veto the new statistical contract. Old bounded gates and evidence
are not regraded. At direction recording no new batch had passed; B0 is now
completed above, while authority flags and physical P7 deferral are unchanged.
Earlier checkpoints below remain historical.

**Point-only observability result — 2026-11-03:**
[Campaign §§43–45](NATIVE_FUSION_INFORMATION_AND_DYNAMICS_CAMPAIGN.md#43-delayed-endpoint-using-ordinary-imu-points--2026-11-03)
evaluates delayed endpoints without precision force spans and independently
replays a shared-history point graph. Both remain above 0.12 m/s. More
importantly, exported exact histories show an information ambiguity under the
declared instantaneous-point / finite-flow-exposure motion model: identical
inputs permit current velocities 0.1305 m/s apart, including a second pair
from the same known initial rest (0.130499978 m/s). This is not a full physical
robot or specific-turn impossibility claim. Priorities now include real
temporal/exposure contracts and justified additional motion information, not
more numerical precision alone. 134 selected tests pass. Admission, production,
F/v16 and physical P7 remain unchanged.

**Delayed-view / actual-input update — 2026-11-03:**
[Campaign §§41–42](NATIVE_FUSION_INFORMATION_AND_DYNAMICS_CAMPAIGN.md#41-explicit-delayed-observation-and-production-wire-audit--2026-11-03)
adds an observation-only view of the existing cache with distinct estimate
windows, availability and age. It has no current-state velocity field and
does not publish the research endpoint through RobotRuntime. Actual bridge
decoder/wire tests confirm missing acquisition bounds and declared measured
exposures. Exact point-to-integral screening does not justify manufacturing
the precise research force spans from ordinary IMU points. The narrow
augmented-input endpoint result is therefore **not** a delivered hardware
result. Original current-time qualification, F/v16, production and P7 stay.

**Original-error dependencies / estimate-time distinction — 2026-11-03:**
[campaign §§36–40](NATIVE_FUSION_INFORMATION_AND_DYNAMICS_CAMPAIGN.md#36-shared-signed-force-transport-consistency--2026-11-03)
completes source-rebuilt force/exposure continuations and validates three
continuous original-error histories. The latest source-rebuilt current width
is **0.135461 m/s**; a separately checked, unpromoted append-only integral pilot
gives **0.134485**, still above 0.12. A distinct acquisition-time velocity
objective is **0.096813 m/s**, explicitly **2 ms old** at availability; it is
not a pass of the unchanged native current-time contract. Precise force spans
remain hypothetical, not hardware inputs. 128 selected regressions pass, with
32 new exact certificates replayed. Next is explicit bounded-lag observation /
input-capability work, keeping current-time prediction and eligibility separate.
Production, authority, F/v16 and deferred P7 remain unchanged.

**Original-error proposal audit — 2026-11-03:**
[campaign §35](NATIVE_FUSION_INFORMATION_AND_DYNAMICS_CAMPAIGN.md#35-original-error-proposal--calibration-norm-screen--2026-11-03)
exports the original-Y relaxation proposal without calling it a trajectory.
All five shared calibration vectors exceed their necessary norm balls.
Fifty valid same-radius planes improve the partial Y screen only 0.21%; it is
not promoted and does not change the §34 scores. Two screen certificates and
policy-derived plane checks replay. Final focused checks pass 17/17. Continue
the original-error state/history consistency audit, not a larger norm grid.

**Signed gyro transport — 2026-11-03:**
[campaign §34](NATIVE_FUSION_INFORMATION_AND_DYNAMICS_CAMPAIGN.md#34-signed-gyro-rotation-transport--2026-11-03)
puts the selected conditional turn below the unchanged width gate:
**0.118420 m/s**, versus 0.12. Original errors still give **0.137175 m/s** and
fail. This is a conditional development-width result, not delivered sensor
accuracy or native/control qualification. 123 selected regressions and 16
focused checks pass; exact certificates/source/history containment pass.
A fixed-certificate budget diagnostic motivates an original-error dependency /
continuous-history audit, not finer transport grids. Production, authority,
errors, F/v16 and deferred P7 remain unchanged.

**Sensor-conditioned coefficient change — 2026-11-03:**
[campaign §33](NATIVE_FUSION_INFORMATION_AND_DYNAMICS_CAMPAIGN.md#33-sensor-conditioned-coefficient-change--2026-11-03)
tightens only the new coarse closure bounds using exact paired geometry and
shared fixed calibration. Turning narrows to **0.122985 m/s** conditional and
**0.142221 m/s** original; neither meets 0.12. Independent point errors remain.
122 selected regressions and 15 focused checks pass. Next is signed gyro
transport of rotation differences, not another graph grid. Production,
authority, errors, F/v16 and deferred P7 remain unchanged.

**Component image-rate checkpoint — 2026-11-03:**
[campaign §32](NATIVE_FUSION_INFORMATION_AND_DYNAMICS_CAMPAIGN.md#32-component-image-rate-envelope--2026-11-03)
combines lever/spin motion and derives whole-cell component bounds without
changing errors or the 2 ms tail. Turning narrows to **0.126893 m/s** conditional
and **0.146233 m/s** original; neither meets 0.12. Inherited certificates are
replayed before backward conditioning. 121 selected regressions and 14 final
focused checks pass. Next is sensor-conditioned coefficient-change bounding,
not another graph grid. Production, authority, F, v16 and P7 stay unchanged.

**Shared-state footprint closure — 2026-11-03:**
[campaign §§29–31](NATIVE_FUSION_INFORMATION_AND_DYNAMICS_CAMPAIGN.md#29-shared-state-whole-window-closure--2026-11-03)
rebuilds the identical retained graph and links original velocity integrals,
acquisition errors and shared geometry. Turning narrows to **0.140853 m/s**
conditionally and **0.160376 m/s** under original errors; neither meets 0.12.
Full-PSD controls isolate the gain. Extra depth links and an existing-cell
continuation add no meaningful benefit and are stopped. All 32 current exact
certificates replay; source/history checks, 120 selected regressions and 13
focused checks pass. Next is a component-wise kinematic image-rate envelope,
not another grid. Production, authority, errors, F, v16 and P7 stay unchanged.

**Whole-window ground-footprint bound — 2026-11-02:**
[campaign §28](NATIVE_FUSION_INFORMATION_AND_DYNAMICS_CAMPAIGN.md#28-whole-window-necessary-enclosure-pilot--2026-11-02)
adds solver-free interval closure with explicit within-cell covariance,
changing-rotation and body-acceleration allowances. The conditional turning
width improves from 0.194883 to **0.184667 m/s**; original errors give
**0.218725 m/s**. Both still fail 0.12. Final interval replays, exact fixed-local
source checks and retained-history containment pass. No uncertainty bound,
production setting, authority, F seal, v16 or P7 rule changes. Next is a bounded
shared-graph closure pilot, not a larger local grid or qualification claim.

**Continuous retained-history construction — 2026-11-02:**
[campaign §§26–27](NATIVE_FUSION_INFORMATION_AND_DYNAMICS_CAMPAIGN.md#26-sensor-only-full-retained-history-construction--2026-11-02)
closes the sensor-only C2 construction/independent-validation blocker for one
conditional quarter-attitude turn. All eight flow factors, 32 hypothetical force
integrals and original point supports are retained. A boundary proposal is
not certified; an explicit interior proposal passes unchanged bounds. The
validated pair separates only 0.00076 / 0.00111 m/s, not a whole-model width
or qualification. 117 selected regressions pass. New exact ground-footprint /
weighted-force identities prepare a whole-window bound; no estimator output,
authority, F seal, v16 or P7 deferral changes.

**Joint moment / direct-PSD checkpoint — 2026-11-02:**
[campaign §§24–25](NATIVE_FUSION_INFORMATION_AND_DYNAMICS_CAMPAIGN.md#24-joint-finite-scalar-moment-pilot--2026-11-02)
exports guarded relaxed extrema, then tests eight shared moment blocks.
Finite planes do not improve widths; a direct PSD oracle with independently
replayed rational Gram certificates improves the favourable conditional turn
only from 0.194893 to 0.194883 m/s, still failing 0.12. Stop expanding this
method. Next is bounded full-history nonlinear construction, not another grid
or a physical-ambiguity claim from relaxed extrema. 114 broad and 8 final
focused tests pass. No production, authority, F, v16 or P7 change follows.

**Same-contract dependencies / reference-frame repair — 2026-11-02:**
[campaign §§21–23](NATIVE_FUSION_INFORMATION_AND_DYNAMICS_CAMPAIGN.md#21-same-contract-angularforce-dependency-continuations--2026-11-02)
tests joint same-ball products, two-sided force transport and existing gyro/rate
norm balls. Best original-error turn pilot is 0.22135 m/s; their conjunction
under the prior hypothetical quarter-attitude context is 0.19489, still above
0.12. Broad local-cut expansion is stopped. A development checker compared
body-axis velocity with fixed-local bounds; it is repaired, and all prior C3
and new pilots pass correct fixed-local reference checks. Production scorer
was already correct. 113 selected regressions and 11 final focused checks
pass. No production, qualification, F-seal or P7 change follows; next work
targets joint nonlinear-history/moment consistency, not another local grid.

**Whole-body audit / conditional calibration-history checkpoint — 2026-11-02:**
[campaign §§19–20](NATIVE_FUSION_INFORMATION_AND_DYNAMICS_CAMPAIGN.md#19-actual-whole-body-impulse-audit-and-conditional-uncertainty--2026-11-02)
checks actual committed contact impulses, independent net wrench and shared
uncertainty controls. No physical joint/model bound is inferred. At eight
retained exposures and **hypothetical** 0.001 rad changing attitude error,
selected forward widths are 0.1144 / 0.1132 m/s (<0.12); turning remains
0.1989 m/s. All six exact-reference containment checks pass. The named E36 pair
is excluded by that tighter assumption, not by the original contract; another
pair is not ruled out. This is a conditional calibration target, not achieved
hardware accuracy or native/control qualification. Defaults, F seal and P7
deferral remain unchanged.

**Richer errors / committed-history continuation — 2026-11-02:**
[campaign §§17–18](NATIVE_FUSION_INFORMATION_AND_DYNAMICS_CAMPAIGN.md#17-richer-pre-acquisition-error-functions-and-coupled-proposals--2026-11-02)
records bounded coordinate and coupled gyro/force searches. Separations remain
small; two coupled coarse optima fail finer checks and are rejected. A new
default-off read-only journal closes the **1 ms simulator-source pairing
blocker**: all seven recovered steps are proven full-dt commits, and all 1,000
transitions match the original capture exactly. Independent new-source sensor
checks pass, while original native replay refuses its distinct schema.
This is not native/control qualification, physical sensor-response validation
or E36 whole-body feasibility. Original bounds/defaults, F seal and P7
deferral are unchanged.

**Historical-conditioning / span-closure continuation — 2026-11-02:**
[campaign §§15–16](NATIVE_FUSION_INFORMATION_AND_DYNAMICS_CAMPAIGN.md#15-historical-conditioning-without-renewed-freshness--2026-11-02)
adds an explicitly separate offline past-factor retention method; old readings
are not retimed or made fresh. Eight exposures improve the three original
widths by about 19–23%. Additional necessary nonadjacent gyro/attitude relations
improve only 0.08–0.44%, so broad expansion of that lever is stopped. Best
maximum full widths remain 0.1304 / 0.1299 / 0.2263 m/s, above 0.12 m/s.
This is not native/control qualification or a production freshness change.
The next constructive family must allow bounded pre-acquisition gyro/force
errors while retaining every original explanation. P7 remains deferred.

**Coupled nonlinear/tail-certificate continuation — 2026-11-02:**
[campaign §14](NATIVE_FUSION_INFORMATION_AND_DYNAMICS_CAMPAIGN.md#14-coupled-angulartranslation-search-and-certified-prediction-tail--2026-11-02)
records 832 deterministic restricted proposals, independent replay and
all-time interval certificates on the original arrived histories. Valid
2 ms-tail pairs have horizontal separation at least 0.0247125 / 0.0227451 m/s.
Some coarse numerical optima fail finer derivative checks and are not admitted.
The no-new-tail restricted search finds only about 0.0001 m/s; that is not
an upper bound or proof of uniqueness. These results establish a prediction
floor but do not explain the large E38 bounds or meet qualification.
Production/authority, the 0.12 m/s gate, v16 and P7 deferral are unchanged.

**Finite-acquisition/full-history-witness continuation — 2026-11-02:**
[campaign §13](NATIVE_FUSION_INFORMATION_AND_DYNAMICS_CAMPAIGN.md#13-finite-acquisition-and-original-history-witness-foundation--2026-11-02)
adds an offline response contract separating point, uniform and unknown
filtering, plus independent nonlinear force/attitude/lever transport checks.
The saved source checks pass; unknown device response stays unavailable.
A conservative analytic constant-translation pair now covers the original
full forward/turn histories, not just startup. Its attained separation is
only about 0.000012 m/s, a **lower** bound that neither explains nor disproves
the large E38 widths. The next angular witness must satisfy all unchanged
motion and exposure constraints. 112 selected server regressions, seven
physics/source checks and the normal server build pass. This is not full
qualification. Production/authority are unchanged and P7
remains deferred; native/control qualification is not unblocked.

**Paired moving-support / partition continuation — 2026-11-02:**
[campaign §12](NATIVE_FUSION_INFORMATION_AND_DYNAMICS_CAMPAIGN.md#12-paired-moving-supports-and-bounded-partition-experiment--2026-11-02)
records separately checked 2/5 ms moving-support sensor sources and a 1 ms
freefall control. A new-audit cumulative-retry bug is fixed; seven real retry
histories still prevent 1 ms moving-support pairing. The new generator's
reflected/axial sign error was caught and corrected independently; production
already had the correct conversion. Point and boxcar force contracts are not
interchanged, and the native replay rejects the new schema. Exact acquisition
diagnostics led to two complete-cover partition pilots; their 0.25–0.28% gain
fails the 10% expansion screen, so that single-coordinate lever is stopped.
108 selected regressions, seven physics/source and 11 final focused checks pass.
Native/control admission and E36 physical realizability remain unresolved;
no physical sensor behaviour was characterised and P7 remains deferred.

**Articulated-window/angular-factor continuation — 2026-11-02:**
[campaign §11](NATIVE_FUSION_INFORMATION_AND_DYNAMICS_CAMPAIGN.md#11-articulated-windows-and-angular-factor-continuation--2026-11-02)
records nine simulator-only windows (1,496 transitions at 1/2/5 ms), exact
uninstrumented-twin agreement, 21 malformed-window rejections and 103 selected
passing regressions. Numerical momentum/cone allocations exist for every
captured transition; this does not prove continuous physical feasibility or
resolve E36's missing history. IMU/camera mount-only sensitivity buys at most
about 1.34% in the selected widths; attitude remains more influential but
still misses. No sensor-history join, runtime/authority change or qualification
is claimed. P7 remains deferred.

**Linked campaign foundation implemented — 2026-11-02:**
[Calibration, angular/product dependence and whole-body dynamics](NATIVE_FUSION_INFORMATION_AND_DYNAMICS_CAMPAIGN.md)
now defines the software-only work and progress ledger. The priority is a
whole-body feasibility audit of the startup pair before expanding expensive
partitions, alongside calibration-sensitivity preparation. Sensor-compatible
motion has not yet been shown achievable by the articulated hexapod. Fixed
offset calibration, dynamic error characterisation, calculation tightening and
new physical-model assumptions are reported separately. Compiled inventories,
an instantaneous mechanics checker and a partial attitude-only sensitivity
pilot are now recorded in [campaign §10](NATIVE_FUSION_INFORMATION_AND_DYNAMICS_CAMPAIGN.md#10-first-implementation-checkpoint--2026-11-02).
Quartering the base attitude allowance leaves selected forward/turn widths
about 0.131/0.221 m/s, still over 0.12. Whole startup-history feasibility remains
unresolved. 101 foundation regressions, 24 final focused checks and four model
checks pass; these are not full qualification. Production/authority remain
unchanged and P7 deferred. The detailed E35–E38 results below are retained.

**Latest common-moment / ambiguity batches — 2026-11-01:** E35 reuses physical
moments across hulls and refines after chronological linking. Its labelled
forward/turn pilots pass independent reference checks, but selected widths
remain about **0.172 / 0.323 m/s**. E37 exact certificate accounting confirms
that removing the 2 ms query delay alone would still leave selected endpoint
widths **0.132 / 0.284 m/s**. E38 adds necessary supporting planes of the same
attitude-error ball (not a smaller error allowance): selected forward/turn
pilots improve to **0.170 / 0.280 m/s**, still above **0.12 m/s**. These are not
complete E35/E38 scores. E36 independently constructs a legal **two-exposure
startup** pair with identical native observations and even hypothetical force
integrals, yet current velocities differ by **at least 0.12107978 m/s**.
Outward integration, a separate 3-D calculation and native packet replay agree.
This is not a retained-walk reconstruction or indefinite-history impossibility
proof. The observer retains both explanations and grants no authority.

**97/97** selected regressions pass at the E35–E37 checkpoint; **20/20** final
focused tests including E38 pass, as do the normal server build and scoped
ASan/UBSan on the new alias test/headers (not all prebuilt libraries).
Qualification is **not** unblocked. Production/defaults/worker selection and
authority remain unchanged, force-integral device semantics remain hypothetical,
and P7 remains deferred. The then-next acquisition-angle/product assessment
is retained in the new linked campaign above, with its execution priority
updated to include whole-body feasibility and calibration sensitivity. Details:
[E35–E38 and next batch](NATIVE_FUSION_CONTROL_INTEGRATION.md),
[machine record](testing-baselines/hardware/practical-native-common-moment-development-2026-11-01.json).

**Earlier complete chronological comparison — 2026-11-01:** E33 composes two adjacent
original exposure graphs with shared equal-time physical states and actual
quaternion-acquisition errors, preserving all old constraints and freshness.
The complete forward/turn maximum velocity full widths narrow from
**0.201 / 0.432 to 0.199 / 0.333 m/s**. All 638 flow frames and 1278 original
query records per trace pass without failures, unavailable outputs or interval
misses; no original support is retimed. All 88 selected regressions pass under
the analysis workload. This remains above the unchanged 0.12 m/s control width
limit and **not qualified**. E34's seven-window single-exposure pilots pass
independent reference checks: the previously worst forward width improves
0.201 → 0.173 m/s, turn 0.432 → 0.423 m/s. This is not a complete E34 score,
and derived-box tightening alone is not the unblock. Fourteen focused tests
and the normal server build pass. The then-next E35 shares the same physical moment
variables across hull refinements, then applies late contraction to the
chronological graph—not changed sensor errors or motion limits.
Production/authority remains unchanged;
force-integral device semantics remain hypothetical and P7 stays deferred.
Details and machine record: [E33–E35](NATIVE_FUSION_CONTROL_INTEGRATION.md),
[record](testing-baselines/hardware/practical-native-temporal-angular-development-2026-11-01.json).

**Earlier complete shared-angular comparison — 2026-11-01:** E30–E32 are implemented
offline, with independent exact-rational/nonlinear source challenges. E31
shares actual quaternion-acquisition errors across force, lever and camera
terms, retaining within-exposure depth/velocity covariance. Both complete
shared and cloned-angle runs pass every original forward/turn reference check.
Most gain comes from the moment constraints; sharing alone adds a small gain.
E32 links those same endpoint errors to gyro integrals with changing-axis and
mount-error remainders. Maximum velocity full widths are now **0.201 / 0.432
m/s**, versus E29's **0.217 / 0.505 m/s**. Both full traces retain all 638 flow
frames and 1278 query records, without misses, failures or unavailable outputs.
This is still too wide and **not qualified**. Its subsequent chronological
comparison and newer pilots are recorded above; source-age limits remain unchanged.
Hypothetical force-integral semantics are not verified device capability.
No production/worker selection, authority, gate or hardware change is made;
P6-N/P6-C remain open and P7 remains deferred. Detailed comparisons and the
test time-base diagnosis: [E30–E33](NATIVE_FUSION_CONTROL_INTEGRATION.md).

**Latest complete force-exposure comparison — 2026-11-01:** E24 now certifies
all **5112 retained forward/turn segments**, with zero integration-error or
domain failures. The new, explicitly additional measurement profile 1225
keeps old raw packets unchanged and uses the whole-source global force cap
of 103 m/s². E25's full graph and E26's fixed-anchor/drift separation narrow
maximum velocity full widths from **0.387 / 0.669 to 0.219 / 0.508 m/s**.
Every original query remains independently interval-contained and available.
E27 intersects both actual endpoint attitudes but adds only 0.024 / 0.027
mm/s worst-width improvement; reject that as the main unblock direction.
E28 proves tighter whole-source caps of 36 / 45 m/s². E29's separately declared
profile 1226 improves widths only to **0.217 / 0.505 m/s**; reject repeated
cap refinement as the main unblock direction. The contract has 616 checks;
all 82 selected regressions, the new source-norm test, final focused tests,
source fidelity, normal server build and scoped sanitizers pass.
These are offline outer-graph certificates under **hypothetical force-integral
semantics**, not physical source capability or qualification. Shared nonlinear
angular coupling and practical usefulness remain
open. Production/worker selection, all authority/defaults, gates and physical/P7
work are unchanged. Details and next E30 batch: [E24–E30](NATIVE_FUSION_CONTROL_INTEGRATION.md).

**Latest changing-axis/source work — 2026-11-01:** E22 independently certifies
force and camera integrals for a new six-window changing-axis synthetic source
and scores every query without misses/unavailable states. E23's accumulated
rotation bound narrows identical-input velocity widths **0.399/0.474 →
0.396/0.471 m/s**, with all hypotheses/errors retained. Still too wide and
**not qualified**. The 80-test regression and scoped sanitizers pass; the
force contract now has 603 checks. E24 starts retained-gait source generation:
six challenging forward/turn segments meet the existing integration error
budget, but full traces/replay and shared angular coupling remain open.
Production, worker selection, gates and physical/P7 work are unchanged. See
[E22–E25](NATIVE_FUSION_CONTROL_INTEGRATION.md).

**Latest analytic exposure comparison — 2026-11-01:** E21's test-only graph
retains raw/camera constraints and explicit endpoint IMU-to-chassis lever
conversion. An independent exact-rational audit contains every one of 128
analytic queries on both planar axes. Under broader angular uncertainty,
velocity width narrows **0.496 → 0.318 m/s**, but both alias explanations remain.
A separately declared, hypothetical continuously fixed-attitude source narrows
**0.242 → 0.066 m/s** and separates the pair; this extra knowledge is **not**
available to the robot. The focused C++ screen passes 2125 checks; all 79
selected CTests, source fidelity, normal server build and scoped sanitizers
pass. Full
changing-axis/retained-gait exposure generation and shared rotation/force
coupling remain open. No acquisition semantics, production source, uncertainty
or control qualification is claimed. Physical/P7 remains deferred. See
[E21–E22](NATIVE_FUSION_CONTROL_INTEGRATION.md).

**Latest explicit-exposure contract — 2026-11-01:** E20 now has a test-only,
separate-stream force-integral contract and chronological session. It retains
changing-rotation, bias/time and gravity terms and returns only IMU-point
delta velocity; 586 targeted checks pass. No old raw packet is relabelled,
no module capability is assumed, and no worker/server source is selected.
The final **63 targeted CTests**, source fidelity, server build and scoped
contract sanitizers pass.
Next is E21's independently generated, separately declared exposure-aware
synthetic comparison; end-to-end qualification is still open. Physical/P7 and
production settings remain unchanged. See
[E20–E21](NATIVE_FUSION_CONTROL_INTEGRATION.md).

**Latest shared-graph/information-limit work — 2026-11-01:** E16/E17's offline
joint graph contracts forward/turn velocity full widths to **0.387 / 0.669
m/s**, with all original exact-reference interval checks passing. Sharing gyro
variables alone adds almost no gain; the solver remains far too slow for
online use. E18 proves a persistent, exact model-class alias with **0.104373
m/s** indistinguishable velocity separation at 200 Hz. It is not the recorded
gait and does not explain its whole remaining width. E19 shows a hypothetical
5 ms acceleration mean distinguishes that pair, but 40 ms averaging does not;
the actual module's acquisition semantics remain unqualified. Next is an
explicit between-sample/exposure contract, not another blind optimizer or
relabelled raw sample. New regression/scoring tools retain all hypotheses,
measurements and authority boundaries. Physical/P7, production and frozen
qualification remain unchanged. **62 targeted tests**, separate source fidelity,
server build, negative scope checks and scoped sanitizers pass. See
[E16–E20](NATIVE_FUSION_CONTROL_INTEGRATION.md).

**Latest direct-reference development — 2026-11-01:** E14 directly encloses
the existing exact C2 reference rather than transferring rounded-curve rates.
Explicit test-only profile 1205 narrows forward/turn velocity full widths from
0.567 / 0.983 to **0.419 / 0.927 m/s**; height widths are 23.37 / 18.65 mm.
All 1278 height / 638 flow queries per trace remain available and exactly
interval-contained. **Still not useful/qualified.** E15's identical-final-
binary recentered-IMU comparison narrows zero velocity axes; reject the dual-
pipeline route. Next is a genuinely shared gyro/lever/camera-offset/body-
motion graph, not repeating independent boxes/old LPs. Fifty-six targeted
tests, final source fidelity/focused tests, server build, seven negative
checks and scoped sanitizers pass. Production, frozen qualification, sealed
research sets and deferred physical work remain unchanged. See
[E14–E16](NATIVE_FUSION_CONTROL_INTEGRATION.md).

**Latest source closure/comparison — 2026-11-01:** E12c closes continuous
reference, numerical normalization, boundary/time conversion and source flow
quadrature checks for the two retained noise-free synthetic traces. All 28253
numeric witnesses per trace pass within existing budgets. This is not physical
calibration or control qualification. Explicit test-only profiles 1203/1204
preserve original inputs/errors and tighten velocity full widths to 0.567 /
0.983 m/s and height widths to about 23 mm, with zero independent interval-
reference misses/unavailable queries. **Still not useful/qualified.** Next is
two-sided derivative residuals and normalized-motion/offset proof composition,
not gate relaxation or runtime promotion. Fifty-four targeted tests, source
fidelity, server build, negative checks and scoped sanitizers pass. Physical
work/P7 and frozen qualification remain unchanged. See
[E12c–E14](NATIVE_FUSION_CONTROL_INTEGRATION.md).

**Latest independent source proof — 2026-11-01:** E12a proves position
acceleration bounds of 9.94 / 9.66 m/s² for the retained forward/turn
polynomials, including coefficient formation, time-conversion checks and
rounded evaluation allowance. E12b bounds normalized analytic segment motion
with the nonzero IMU lever; force-rate bounds are tighter but still large.
Rounded normalized-state evaluation and cross-segment continuity/error
allocation remain open, so **no complete motion contract or control admission**
is claimed. No observer/profile/default or physical setting changes. Fifty-one
targeted tests, source fidelity, normal server build and retained packet/truth
byte checks pass. Next is E12c's continuous-source/numerical-error contract,
not using sampled peaks as replacement limits. See
[E12](NATIVE_FUSION_CONTROL_INTEGRATION.md).

**Latest geometry/source-domain audit — 2026-11-01:** E10b's separately tagged
optimistic rigid-geometry experiment still gives 1.14 / 2.05 m/s forward/turn
widths; it is **not** an original-model bound or qualification. Ordinary replay
and regenerated forward packet/truth bytes remain unchanged. E11's read-only
audit identifies separate between-knot reconstruction curvature and loose
unsplit hulls: numerical acceleration hull subdivision reduces roughly 27 to
10 m/s² for the same polynomial. That arithmetic is not yet certified and no
motion profile was changed. Next is independently checked source enclosures
and reconstruction provenance, not more calibration fitting. Forty-nine
targeted regressions, final focused tests, source fidelity, normal server build
and scoped sanitizers pass. Production, frozen qualification and physical
settings/testing remain unchanged. See [E10–E12](NATIVE_FUSION_CONTROL_INTEGRATION.md).

**Latest chronological/certified-relaxation development — 2026-11-01:**
E8a/b's shared two-exposure graph and E9's conservative assembled-LP certificate
are implemented offline. Forward/turn maximum current-velocity widths are
1.223 / 2.266 m/s, with zero endpoint/current reference misses. The additional
gain from history over the identical single-exposure LP is only 0.51% / 0.93%:
most improvement is algebraic, not a breakthrough in temporal inference.
The certificate covers the assembled relaxation, not physical qualification;
shared calibration/nonlinear dependencies and uncertain timing remain open.
Forty-eight targeted regressions, source fidelity and normal server build pass.
E10a's source audit rejects treating all bias/base errors as constant unknowns;
E10b must first quantify eligible geometry's leverage. No runtime/worker/default,
gate, frozen qualification or physical setting changes. See the
[E8–E10 campaign](NATIVE_FUSION_CONTROL_INTEGRATION.md).

**Latest coupled-motion/global-relaxation development — 2026-10-31:** E6's
weighted changing-axis identity, typed coupled increment graph and integrated
force-error constraints pass controlled containment tests, but do not improve
the broad forward/turn chassis bounds (1.24 / 2.80 m/s). E7's separate offline
global LP relaxation also leaves both retained bounds unchanged. This rules
out that relaxation as an immediate fix, **not** the full nonlinear model's
observability. No optimizer output enters an estimator. The next software
direction is chronological cross-exposure constraint retention, preserving
original source/frame/bias/timing identities. Qualification and native control
integration remain open; physical work stays deferred. See the
[E6–E8 campaign](NATIVE_FUSION_CONTROL_INTEGRATION.md).

**Latest shared-exposure development — 2026-10-31:** E4c is integrated into an
unselected test-only body-camera solver. All 14 traces retain every scored
output/reference; maximum chassis velocity width improves 22.3%, to 2.80 m/s.
Height width remains 73.3 mm: **still not useful or qualified**. A shared-height
displacement extension adds little in pilots. Report-only equation diagnostics
point next to coupled within-exposure motion constraints; their artificially
exact-term results are NOT valid estimates or physical bounds. Forty-six
targeted regressions, source fidelity, scoped sanitizers and normal server
build pass. No runtime selection, gate/default, frozen qualification, physical
setting or control authority changes. See the
[E4c–E6 continuation](NATIVE_FUSION_CONTROL_INTEGRATION.md).

**Latest point-state/shared-gyro development — 2026-10-31:** the typed IMU-point
candidate is implemented and unselected. All 14 streams retain every scored
output and chassis reference, but each stream's maximum chassis width stays
unchanged (worst 3.60 m/s). Collecting shared gyro coefficients improves
internal point bounds in forward/turn pilots, not the final maximum; no
promotion follows. The next shared-exposure method now has a tested
noncommuting gyro-integral kernel and original-attitude endpoint proof factory
(6,021 checks), not yet a flow-solver integration. Forty-five targeted
regressions, source fidelity, scoped sanitizers and normal server build pass.
Production/worker selection, frozen qualification, physical settings and
control/uncertainty authority remain unchanged. See the
[E3b–E4 continuation](NATIVE_FUSION_CONTROL_INTEGRATION.md).
Older “next candidate/not implemented” statements below are retained historical
checkpoints, not current pending-work status.

**Latest rate/local-information development — 2026-10-31:** explicit 200 Hz
synthetic IMU/quaternion input retains all 46,550 old common payloads and adds
35,784 independent evaluations. Rate alone barely narrows walking bounds.
A 1 ms whole-span partition reduces the worst current velocity width to
3.60 m/s, still not useful/qualified; all 14 streams retain availability and
reference containment. Typed multi-support intersections pass but add no
further benefit in the broad forward/turn pilots. Separating 200 Hz source
admission from 100 Hz analysis keeps all 82,334 packets and substantially
reduces compute, without qualifying a deadline or changing the real worker.
The dominant body-origin IMU lever/alpha error term is now quantified;
2,817 independent IMU-point kinematic identity checks pass. The next candidate
must explicitly estimate at that physical point and transform back, not disable
the old body's correction. Forty-three targeted regressions, scoped sanitizers
and normal server build pass. Physical settings, frozen qualification and
control authority are unchanged. See [E1–E3 continuation](NATIVE_FUSION_CONTROL_INTEGRATION.md).

**Latest integrated candidate development — 2026-10-31:** sensor-derived
whole-span camera proofs, uncertain-boundary integrated geometry and an
unselected current-velocity pipeline are implemented. Using hard range-rate,
planar-acceleration and attitude-rate constraints already in the same declared
model restores 17,892/17,892 vertical and 8,932/8,932 flow queries on the 14
development traces, with no available-output containment misses. Widths still
reach 73.3 mm height / 4.52 m/s velocity: **not useful/qualified for control**.
Same-time reuse preserves original evidence/fault/expiry checks and reduces
repeated work, but full grouped WSL compute remains milliseconds, not the
tick-only latency. A separately versioned numerical interval-system contractor
was compared without changing the physical model or any production path.
The numerical contractor finishes all 14 streams without missing outputs or
reference containment; velocity width improves to 4.08 m/s but remains red.
A new analytic alias test proves a deeper limit: admissible 100 Hz IMU / 20 ms
flow histories can be identical while current velocities differ by 0.1778 m/s.
This concerns the broad model/current velocity, not the frozen gentle-model
exposure mean. Next is explicit higher-rate/time-local inertial development,
alongside shared attitude/gyro integrals—not a wider admission gate.
The older results below remain historical evidence, not current pending-work
status. See [D4 continuation](NATIVE_FUSION_CONTROL_INTEGRATION.md).

**Latest gait/exposure development — 2026-10-31:** D2 generates independent
20 ms flow/range/IMU packets from 14 reconstructed C2 gait trajectories, keeping
scorer truth separate. D3's explicit full-trajectory-bound extension is rejected:
only 1,778/17,892 current vertical queries and 1,778/8,932 flow queries are
available, with widths reaching 0.226 m / 105.9 m/s. This is not qualification.
D4 adds an unselected bounded mean-to-current inertial transport and an
integrated changing-camera-geometry solver; 1,999 algebra/fault checks pass.
Mean transport retains every allowed acquisition time; integrated geometry still
rejects uncertain endpoints. The remaining software work is time-local
sensor-derived whole-span proof production and test-local observer integration,
not more global-bound inflation. No sensor-error/freshness gate, frozen score,
production selection, physical calibration or authority changes.
See [D2–D4 evidence and continuation](NATIVE_FUSION_CONTROL_INTEGRATION.md).

**Latest mechanical integration development — 2026-10-31:** the actual
articulated plant, runtime and controller pass 14 paired baseline/interval-oracle
primary cases, paired 60 s standing and an explicit base-estimator height-bias
negative control. A world/body velocity-frame defect is corrected; the optional
shared simulation clock is rejected by real/asynchronous bridges before init.
Thirty-three targeted regressions pass. This is NOT the native observer in the
mechanical loop. Its historical gentle-motion profile assumes 0.05 m/s² planar
component acceleration; these gait traces reach 2.81–4.76 m/s². A read-only audit
therefore excludes reuse of that profile unchanged. Both estimator variants
also remain below the separate 70% translation goal (42–57%); recovered plant
rollbacks and walking iteration-budget misses remain visible. No gate/default,
physical calibration or admission changes. The next software sequence is an
independent gait packet model, explicit gait-domain contract and bounded
within-exposure IMU propagation before fresh observer/feedback evaluation.
See [C5/C6 evidence and next batches](NATIVE_FUSION_CONTROL_INTEGRATION.md).

**Latest integration preparation — 2026-10-31:** an API-only, default-disabled
simulation interval aid now connects an explicitly supplied observer cache to
the runtime estimate. It pins the synthetic model/source/clock context,
propagates analysis-time height and exposure-mean velocity to the raw-state
time, and preserves base XY position, heading, joints and contact fusion.
Its experimental nearest-marginal-box point policy is not a posterior or a
robust-control proof. A separately enabled bounded prediction bridges missing
flow only with fresh vertical/IMU support and growing bounds; it never renews
measurement timestamps. Thirty targeted regressions, ten repeats of both new
tests, adapter/gate sanitizers and normal/test-tree server builds pass.
Real/asynchronous hardware and active duplicate aids are
rejected before bridge initialization; startup, evidence expiry and faults
inhibit the selected path. The normal application still selects no producer,
and native calibration, P6-N/P6-C admission and P7 remain deferred/open.
See [control integration preparation](NATIVE_FUSION_CONTROL_INTEGRATION.md).
This does not alter or extend the frozen component qualification below.

**Latest qualified software component — 2026-10-23:** practical plan
§§8.44–8.46 record **4,000/4,000** fresh frozen trajectories passing unchanged
conditional set-observer gates, with all original scores independently
recomputed and integrity checked. No containment loss or missing output occurs.
Worst height error-bound RMS 9.829 mm, planar RMS 20.626 mm/s; these are not
point RMSE or calibrated confidence. Time-aligned geometry closes the numerical
wrapping miss without tightening sensor/model budgets. Both earlier failures
stay failed. Default-null API telemetry injection, actual server/runtime/UDP/
visualiser parsing and a separate read-only interval panel are implemented;
53 server and 21 visualiser regressions pass, with both apps built. No normal
producer auto-start, physical profile/calibration, active fusion/control change,
general native/uncertainty admission or P7 work follows. Physical validation
remains deferred. The exact frozen component and later delivery are recorded
separately, not passed off as one byte-identical tree or robot qualification.

**Earlier frozen continuation — 2026-10-23:** practical plan §8.43 records a
36-direction common-kernel observer with exact geometry memoization and explicit
tick/flow scheduling. 128 development cases, 24 boundary probes, four paced
regimes, 44 focused tests, the older API's long replay and sanitizers pass.
A new interleaved 4,000-trajectory evaluation stopped **unqualified at 3,106**:
wider changing-motion trial 775 has height error-bound RMS 10.009526 mm against
10 mm. Containment, availability and compute pass. All original scores were
recomputed and integrity checked. A separate uninterrupted 600-second
new-schedule replay passes as supplemental development, not retroactive frozen
preflight. Native, physical uncertainty, control and normal app selection remain
off for that candidate. Neither consumed failure is rescored into admission.
The subsequent independently frozen component and delivery result is above.

**Earlier frozen evaluation — 2026-10-22:** practical plan §8.41 records expanded
compound motion/mount/error development and complete original-input traces.
Paced testing exposed a real availability miss; exact prefix/checkpoint reuse
improves the named case from 218/300 to 299/300 flow outputs and 18 ms to 3 ms
queue-plus-compute p99 upper bin without changing ages/bounds. 92 expanded
development cases, 43 focused tests, the long replay and four paced regimes pass.
A new frozen evaluation stopped **incomplete and unqualified after 1,007 trials**.
All 1,000 nominal cases pass. Wider trial 4 has current-height error-bound RMS
10.350 mm against 10 mm, despite full availability, zero containment violations
and passing cost. A read-only audit recomputes all 1,007 raw-trace scores and
confirms this decision. Tighter valid outer propagation is the next experiment;
the failed seed range cannot restart or become a new qualification set.
Native, physical uncertainty, control admission and normal app selection remain
off. Any future independently frozen pass is conditional software-set qualification only.

**Earlier independent development — 2026-10-22:** practical plan §8.40 records an
independent forward generator/scorer and a fixed-grid correction for missing
startup support and per-arrival proof-buffer exhaustion. The broader development
campaign exposed two conservative height-usefulness misses; a twelve-direction
outer set now passes 92/92 development cases and 42 focused tests including the
long replay. This is development, not sealed qualification.
All native/uncertainty/control admission and normal app selection remain off.

**Latest vertical observer — 2026-10-22:** practical plan §§8.38–8.39 add
output-specific height, gravity/lever-aware acceleration, joint bounded
vertical state, canonical fixed-lag replay and an integrated observation worker.
38 focused CTests plus a separate 600-second event-time replay pass. Directional
rotation and height-pair speed bounds improve development usefulness without
reducing sensor-error assumptions. Seven-profile preflight is not independent
qualification; no point-estimate/95%-coverage score, app selection, physical
operation or control authority was added. N7 remains preflight-only; N8 gated.

**Latest conditional path — 2026-10-22:** practical plan §§8.36–8.37 add bounded
native history, native interval geometry and an explicitly owned source-view
observation session. 33 focused server regressions and four new sanitizer suites
pass. Original timing intervals, source identities, shared effects and 50/150 ms
age limits remain; cache gaps/evictions are reported. Declared-model enclosures
are not calibrated confidence or native point-estimator admission. The normal
app selects no new producer; P6-N/P6-C remain open and P7 remains deferred.

**Latest readiness preparation — 2026-10-22:** practical plan §§8.32–8.35 add
configuration/receipt profiles, a full native-reader/TLS/server 100 Hz replay,
interval input enclosures and write-free calibration plans. Wire cadence is
not lossless fusion delivery; late cached observations remain visible and the
50 ms native fast-input guard is unchanged. There is no native point estimator/
event-history admission, continuous coverage claim, physical operation or
production selection. P6-N/P6-C remain open; P7 remains deferred.

**Software-only continuation — 2026-10-22:** practical plan §§8.29–8.31 separate
P6-S bounded software-observation delivery from continuous confidence/native
admission. Native evidence audit retains 11 unknown premises and reveals about
25 Hz raw IMU delivery, not 100 Hz. Uninterrupted ten-minute functional tests
pass, but native-like 25 Hz and shifted 50 Hz fail unchanged availability gates
(75% / 65%); these remain **unsupported**, not green admission. The separate
continuous software producer never inherits calibrated intervals or control
authority. Physical work remains deferred; the legacy general-admission flag
and normal estimator selection remain false/unchanged.

**Bounded source/library delivery — 2026-10-22:** practical plan §§8.27–8.28
add default-off observation caching, explicit calibrated-region telemetry/UI
and a versioned production worker factory without truth/fitting dependencies.
Namespace-only fidelity and 12,291 paired checks pass; 74 regressions and
sanitizers pass. Actual-server production-factory profiles process 962/962
inputs, with no loss or active-estimate changes. Native/unknown/off creates no
worker. The normal app still selects none; no native/control/overall P1–P6
qualification is granted. Next: native evidence descriptor/offline capture
audit and a separate continuous-session contract, not repeated six-second
requalification. Earlier qualification/scoring records remain immutable.

**Bounded software qualification — 2026-10-22:** block-v1 passes the independent
once-only comparison across 3,000 fresh runs: all nine coverage/accuracy screens,
minimum lower bound 0.9341, 100% point/region availability and no width rejection.
Clean/contended real-server-loop/in-memory-worker profiles and 161 fault/recovery
checks pass; 71 focused/regression tests are green. A read-only checker produces
a source-bound **synthetic-contract / reference-host** qualification record.
This does not regrade either older failure, select a normal producer, qualify
native noise/timing/mounts/arbitrary bias, set on-wire confidence or grant control.
Overall P1–P6 completion and P7 remain open/deferred. Practical plan §§8.24–8.26
record the exact scope, immutable data, known flow-bias limitation and next work.

**Tail/calibration continuation — 2026-10-22:** complete 15-factor density,
independent-run and random-time calibration development pass without changing
point estimates, covariance or hard bounds. A distinct new once-only software
comparison still fails Laplace velocity/joint coverage (0.8884 / 0.8942);
accuracy and availability pass. The original Gaussian comparison remains
failed and unchanged. A no-trial beta-binomial audit quantifies finite
calibration/evaluation power; it does not explain away either miss. A new
all-output calibrated-region foundation and chronological cached adapter are
implemented/test-only, not statistically scored or selected by runtime. No
full admission, native calibration, producer/default
or control authority is added; P7 remains deferred. See practical plan
§§8.19–8.23 for immutable artifacts and the next implementation sequence.

**Heading display / fresh comparison — 2026-10-22:** the separate level
body-heading exposure telemetry variant, cached adapter, actual UDP/parser
round trip and visualiser are implemented. Timestamp precision, independent
age expiry, local display timeout and authority fences are tested. The new
600-trial frozen software comparison was scored once: accuracy, separate
height/velocity coverage and continuous observation availability all pass;
heavy-tail joint coverage is 185/200, confidence lower bound **0.8884 < 0.90**.
Overall qualification therefore fails. No interval, gate or trial count was
changed. Independent distribution controls illustrate why a correct covariance
need not give Gaussian joint coverage, without proving this miss's cause.
The bounded single-exposure and independent-run references now exist; see the
later continuation above. No native timing/noise qualification, normal-runtime
producer, control authority or P7 activation is added. See practical plan
§§8.15–8.17 and its archived one-shot results.

**Local-heading flow continuation — 2026-10-21:** causal multi-rate height and
vertical-speed covariance now feed a finite-exposure flow observation in a
gravity-aligned body-heading frame at exposure midpoint, without absolute yaw.
Three 200-trial changing-motion development regimes pass: height RMSE
7.8–8.6 mm, velocity RMSE 7.2–8.0 mm/s, minimum joint-coverage lower bound
0.9562 and packet availability 100%. A separate actual-server-loop/in-memory
bridge profile has 100% continuous observation availability and 244 µs p99
queue-plus-compute time, without active-state contamination. Existing
uncertainty bounds are enforced, not loosened. This is not world-XY/current
velocity, fresh held-out admission or native timing/noise qualification. New
frame telemetry and normal-runtime producer selection remain open; active
estimator/defaults/authority are unchanged. See practical plan §§8.13–8.14.

**Native/multi-rate continuation — 2026-10-21:** the sonar's 100 ms minimum
period cannot meet v3's all-inputs-younger-than-50-ms policy. A separate
test-local height/velocity/bias predictor now uses 100 Hz acceleration and
10 Hz range, preserving separate ages. Its prospective development passes
600 trials: height RMSE 6.3–7.7 mm, lowest coverage lower bound 0.9181,
continuous availability 100%. This explicitly revised source contract is not
an admission of v3 or a production age-limit change. Native channel provenance,
offline timing metadata and body-origin acceleration geometry are tested;
native timing/temporal covariance remain unqualified. The final screen passes
24 focused server, 10 runtime and 20 visualiser tests plus independent sanitizer
controls. No ordinary runtime producer is selected, full admission is open,
and P7 remains deferred. See practical plan §§8.9–8.12 for scope/evidence.

**Practical continuation — 2026-10-21:** joint height/velocity geometry,
shared covariance, conservative temporal fusion, finite exposure history,
observation worker, cached-source telemetry API and visualiser are now tested.
The new comparator clears targeted twice-variance range-noise development
checks; arbitrary persistent flow bias remains undetected. A bounded synthetic
native-packet joiner is implemented, not a physical source adapter. Continuous
availability restricts the eligible source profile: the historical v2 held-out
packet score does not qualify its 30 ms / 40 Hz profile (70% fresh between
packets). Current v3 has no fresh held-out admission. See practical plan
§§8.5–8.7. Active estimator/defaults/authority remain unchanged; P7 is deferred.

**Product-direction decision — 2026-10-21:** the user agreed to make bounded,
useful local fusion the primary delivery track and retain full-history inference
as bounded offline research. See the new
[practical fusion delivery plan](PRACTICAL_FUSION_DELIVERY_PLAN.md) for the explicit
prospective acceptance contract and P1–P7 batches. It does not regrade any result
below or qualify existing research/runtime fusion. Implementation, production
authority and defaults are unchanged by this documentation decision.

**Date:** 2026-10-21  
**Audience:** humans deciding how to get from the completed software proof to
fusion that is useful on a robot (long horizon, online, accurate enough).  
**Companion (authoritative campaign log):** [STATE_ESTIMATION_FUSION_CAMPAIGN.md](STATE_ESTIMATION_FUSION_CAMPAIGN.md).  
**Deferred sensor plan:** [MATRIX_TOF_TERRAIN_FUSION_PLAN.md](MATRIX_TOF_TERRAIN_FUSION_PLAN.md).

**Working implementation plan:**

**Current continuation (§§45–46):** exact test-only complete-path memoization
passes **73** original-payload comparisons (**283,648** retained rows unchanged).
Four same-stream long timing pairs show **38–40% less CPU**, approximately
**1.61–1.66×**, not an online latency qualification. No new draws improve the
existing **~0.029 vs 0.005** reference precision miss. The explicit cache stays
default off. Independent Release / ASan+UBSan / ThreadSanitizer checks pass
**19,567** integrated assertions, **715** finite normalizer assertions and
**3,181** conditional-adapter assertions at that checkpoint. The next integrated
conditional reference driver and joint normalizer/functional batch uncertainty
pass **37,021** estimator and **14,701** expanded adapter assertions in all three
independent modes; all **31** focused CTests pass. Its fixed short pilot passes
point gates but has CDF batch SE **0.00750087 > 0.005**. The fixed **24/24 + 8/8**
screen now passes; both exact-replayed long exports still miss precision,
**0.0295345 / 0.0265718**. Independent influence/IPS checks agree and all **33**
focused tests at the covariance-audit checkpoint pass. The current conditional
recipe is **not admitted as a qualified reference**. The new exact small
Gaussian fault-cavity foundation (§47) passes **2,141** assertions in each
independent mode; original-model adapter and variance forecast remain open.
It sums all selected fault explanations, not selecting one or moment-matching
the resulting mixture. All **34** final focused CTests pass (68.97 s); all raw
evidence is archived and checksummed. All six original
priors and fault explanations remain. Production,
F and the 50 ms worker gate are unchanged; fusion is **not promoted/unblocked**.

**Completed continuation (§§42–43, 2026-10-21):** the explicit test-local
joint model-at-root/history kernel is implemented. Exhaustive model-dependent
raw-label controls pass **38,911 checks**; continuous dense/restart/current-output
and ownership checks pass **19,355** in independent Release, ASan/UBSan and
ThreadSanitizer builds, including eight new f512 serial/parallel scan pairs.
All **25 focused CTests** pass. All old-method pilots and the full sweep
compatibility screen preserve the complete typed output. New joint-root pilot
and **24/24 + 8/8** pass (worst **0.075737 SD / 0.0336914 CDF**, 131,072 retained
outputs checked). Both long probes complete (**96.85 / 98.57 s**), but worst
calibration batch-MCSE **0.05779 / 0.05788** does not establish improved
precision per CPU; no reference resolution or production authority follows.
A separate read-only rank/folded/functional-ESS auditor passes **312 checks**.
The precision-budget audit explicitly separates the 256-row long cost probes
from the thousands of effective rows needed for a resolved calibration CDF;
it changes no old score, budget or gate. §44's fixed four-request budget rung
completes all slots and validates 4,096 retained outputs: original CDF batch-MCSE
**0.0284–0.0295**, still above 0.005. §45 now targets exact duplicate complete-path
work before another numerical budget, not an automatic extension until a pass.
Production and F remain unchanged. Evidence:
`testing-baselines/hardware/fusion-joint-root-history-report-2026-10-21-01.json`.

**Latest completed (§41, 2026-10-21):** deterministic parallel independent
chains now replay the original outputs exactly. Release/ASan/UBSan/ThreadSanitizer
pass **10,312** integration checks; all **22 focused CTests** pass. The 38-request
typed/signed-zero payload audit passes across all fixed method pilots, the full
sweep short screen and both long contexts. A same-binary long timing pair is
**289.53 s serial / 97.94 s parallel** (2.96× observed wall speedup, more total
CPU; not online qualification). Serial remains default; production is unchanged.
Reference precision is still unresolved: calibration CDF batch-MCSE is about
**0.05**, not the **0.005** target. An exploratory conditional-model calculation
does not close that gap and does not replace old scores. Working-plan §42 now
specifies the next test-local joint model-at-root/history experiment; it is not
implemented or promoted. Evidence:
`testing-baselines/hardware/fusion-parallel-chain-replay-report-2026-10-21-01.json`.

**Latest continuation (§40, 2026-10-21):** the whole-history local bridge sweep
is now an explicit test-only option. It updates each current full likelihood
before the next local move and exact terminal model/output calculation.
Release/sanitizer checks pass **10,280** contracts; all **21 focused CTests** pass
including the next independent-chain executor foundation.
All three complete prior-method controls retain old sampled paths. The new
fixed sweep pilot and full **24+8** screen pass (worst mean **0.104890 SD**, CDF
**0.0334473**, 131,072 retained records checked). Both long trials complete in
**291.17 / 292.08 s**. Input split R-hat maxima improve from **3.833 / 2.506**
to **1.267 / 1.330**; previously starved intervals get 80 opportunities per
chain. State-mean diagnostics are mixed: this is progress on exploration, not
a qualified long reference, coverage or online/production authority. Next is
parallel reference-throughput integration; its **unconnected** executor passes
262,169 checks in Release, ASan/UBSan and ThreadSanitizer. Evidence:
`testing-baselines/hardware/fusion-innovation-bridge-sweep-report-2026-10-21-01.json`.

**Latest completed (2026-10-21, working-plan §§33–37):** the complete wide
PGAS path/export now runs through f512 without discarding original inputs,
labels or any of the six prior alternatives. Final-binary pilot and full
**24/24 + 8/8** short screen retain every sampled path (131,072 retained states
independently reconstructed; worst mean **0.0825896 SD**, CDF **0.03125**).
Both long cost pilots complete, **447.76 / 445.71 s**, 256 retained states each.
Old initial inputs now refresh in every chain; some middle/late history still
explores poorly (maximum input split R-hat **5.339 / 2.233**, descriptive only).
This is progress beyond frozen initial ancestry, not resolved long uncertainty.
All **18 focused CTests** and independent Release/sanitizer checks pass.

Next: explicit exact MH-AS cost reduction, then coupled model-at-root/history
inference if needed. Exhaustive finite controls for both directions pass
**1,849 checks**; neither new transition is connected to the continuous sampler.
Complete-future AS stays the test comparator. Long reference/coverage, online
age/50 ms availability and production authority remain unqualified; F is sealed.
Report: `testing-baselines/hardware/fusion-wide-history-pg-report-2026-10-21-01.json`.

**Current continuation (§38):** the explicit test-local full-future MH ancestor
option is now implemented; categorical AS stays the default/comparator. Both
independent builds pass 3,205 contracts, including f512 full-restart ratio audits.
The same-binary categorical pilot retains old paths, and the new MH pilot passes
unchanged gates (mean **0.093763 SD**, CDF **0.0336914**, 24 s offline). Full
MH and default control screens now pass completely; categorical sampled paths
remain unchanged. MH's full short screen has worst mean **0.0964162 SD**, CDF
**0.0466309**. Its two long pilots complete in **228.54 / 231.53 s**, about half
the baseline cost, but input split R-hat maxima **5.340 / 3.303** leave long
exploration unresolved. MH stays explicit/test-only, categorical stays default.
Report: `testing-baselines/hardware/fusion-wide-mh-as-report-2026-10-21-01.json`.

**Completed earlier integration (§39):** the four-frame original-innovation Gaussian bridge
is now an explicit default-off test-local sampler option. Full original nonlinear
continuation corrects each proposal before terminal exact six-model Gibbs;
no noise/prior change or hypothesis deletion. Independent Release/sanitizer
integration checks pass **10,150 checks**, including dense/full-restart parity,
domain/numerical rollback, current output/model diagnostics and two f512 scans.
The complete same-binary categorical/MH controls retain previous paths; the
bridge pilot and full **24+8** screen pass (worst mean **0.116762 SD**, CDF
**0.0471027**, 131,072 retained records reconstructed). Both long trials complete
in **238.80 / 234.21 s**; input split R-hat maxima **3.833 / 2.506** still leave
long exploration unresolved. No production/default change. The next unconnected
tiling-sweep foundation passes **56,976 Release/sanitizer checks** and a stale-
likelihood negative control. All **20 focused CTests** pass. Next integrate that
sweep to improve local proposal opportunity, not increase global draw budgets.
Nothing qualifies long mixing, coverage, 50 ms availability or production
authority. F remains sealed. Evidence:
`testing-baselines/hardware/fusion-innovation-bridge-report-2026-10-21-01.json`.

**Current batch (2026-10-20):** §31's test-local chronological likelihood adapter
passes independent Release/sanitizer and all 16 original-source audits through
f64. Its same-stream full PGAS pilot and complete **24/24 + 8/8** adapter screen
pass with zero changed path rows and all 131,072 retained records independently
reconstructed. Wide raw-label storage and constant-cadence original-innovation
schedule foundations pass their separate tests through 512 labels/513 blocks;
the sampler is still capped at f64. No long-history or live-worker qualification.
Thirteen focused CTests pass. The historical result ledger below remains unchanged.

**2026-10-21 continuation:** §32 connects complete wide labels/innovations to
fixed-history replay through 512 frames. Initial all-six-model contracts pass
against an independent full-batch Gaussian oracle (36 long comparisons). Frozen
Release/sanitizer and all 16 original-source compatibility audits pass: all
393,216 comparisons retain likelihood/mean/covariance **exactly**. Fourteen
focused CTests pass. Wide replay is admitted to the next test-local kernel
batch, not to production. This is not a long-history sampler, mixing/coverage
or realtime qualification.

**2026-10-21 incremental/kernel continuation:** §§33–34 add the identity-bound
prefix boundary and separate wide PG/PGAS driver. Release/sanitizer prefix
contracts pass (35,712 checks / 2,652 bitwise comparisons); all 16 source audits
retain 393,216 final comparisons exactly. The kernel passes 128 exact paired
short scans and four f512 plumbing scans in both builds. All 17 focused CTests
pass. Fixed pilot/full short screen and long cost experiments follow in that
order; this does not yet qualify long inference, uncertainty or worker age.

[Fusion research review and implementation plan](STATE_ESTIMATION_FUSION_UNBLOCKING_PLAN.md)
records the 2026-10-19 literature review, reference-resolution and exact-node
work, proposed exact measurement-subspace reduction, and the path to a bounded
online estimator. It adds prospective acceptance/decision rules without
rewriting the historical results or qualifying production fusion.

**2026-10-20 continuation:** accounting and C2 null-sampling defects repaired.
Gaussian physical recursion remains **18/24** (not promoted). The new bounded
nonlinear-input / exact conditional-motion filter clears **24/24 development
comparisons + 8/8 short-case computational diagnostics** with an explicit
two-population budget (3,072 particles across all six original model nodes).
It retains the original Gaussian priors and both fault likelihoods; the newest
two raw labels are summed analytically rather than Gaussian-merged. Exact
state compaction and declaration-driven retirement preserve the result.
The persistent observation-only session preserves that accuracy but publishes
**0/112** windows within 50 ms once serial summary/publication work is included;
the explicit six-worker summary experiment reaches only **1/112**. Subsequent
compact output and branch-copy work retain accuracy and reach **24/112**
timely windows, with a **60.5 ms** median update. The actual asynchronous worker
still overflows at **13 offered windows** in the final 40 ms-cadence tests.
Its retention, age, cancellation and ingress-generation fences are implemented.
A subsequent explicit **one-label delayed-sampling** experiment retains
**24/24 + 8/8**, with a **34 ms** median update and **90/112** timely development
windows. All three paced runs complete **32/32** without overload/loss, but
**15–23/32 completions remain stale** in the tests-preset build. An independently
rebuilt optimized candidate is numerically identical, makes **96/112** windows
timely (all 96 fresh arrivals), and has **0/5/7** stale completions in its three
paced runs. This is promising but not repeatable deadline qualification.
Two labels remain the default; the new
candidate is opt-in/test-local. Queue capacity and 50 ms remain unchanged.
Further exact particle-storage compaction (§19) preserves both methods'
frozen outputs, including evidence and genealogy. All 69 focused contracts and
five independent Release/sanitized targets pass. One-label paced tests-preset
runs have zero stale completions (3/3 short runs), but independent optimized
repeats have **0/12/0** stale completions. Do not promote from the clean subset;
§20 adds sustained age/service/genealogy diagnostics. Production remains unchanged.
That follow-on batch is now implemented and independently verified (70 focused
contracts; six Release/sanitized targets). Optimized 10.24-second runs each
commit 256/256 with no overload/loss and identical final moments, but actual
stale counts are **27/0/21**. Long-history computational-repeat diagnostics
follow in §21; no timing, reference or uncertainty qualification is inferred.
The §21 long-history numerical screen completes all 16 runs, but at f512
between-stream CDF SD grows to **0.260/0.307** (drift/missing). Exact
reconstruction confirms gain-marginal variability is model-evidence-weight
variability, not a CDF-export error. This is a remaining numerical blocker,
separate from service timing. §22 tests common-start model streams explicitly
and offline; its short 24+8 screen passes, but long-history CDF SD worsens to
**0.311/0.360**. The common-start pilot is rejected as a solution, kept only
for reproduction. §23 indexed substreams fail the short CDF gate (23/24) and
are rejected before a long run. §24 resolves the frozen histories: f512
model-weight between-stream SD is **0.260/0.307**, with original ancestors
collapsing to one while ESS stays high. The separate coupled-resampling trial
passes 24/24 + 8/8 (worst CDF **0.0423**) and lowers long CDF SD to
**0.223/0.285**. Retained as promising only: f512 model-weight SD is still
**0.206/0.285** and ancestors still collapse to one. The follow-on one-move
prior-proposal rejuvenation fails the short CDF gate (**22/24**, worst
**0.0651**; label redraw still **22/24**) and is rejected before a long run.
Eight evidence replicas do not meet the predeclared f512 weight-SD cut
(**0.207/0.164**). Equal-weight rejuvenation passes the short screen but
worsens drift f512 CDF SD to **0.290**, so it is not a long-history solution.
No production/default/authority change.
The subsequent independent short-reference audit (§27) completes 32 evidence
streams and two four-chain MCMC calculations. Pool/MCMC CDF disagreement is
at most **0.01284**; the old indexed miss is reference-sensitive, not
retrospectively passed. A finite full-history particle-Gibbs oracle shows why
refreshing paths inside six fixed models does not by itself correct their
accumulated evidence weights. That finite oracle alone did not implement or
qualify the continuous joint-history candidate. The continuous model-conditional
replay seam (§28) subsequently checks all 32,768 retained states against all
six alternatives (196,608 model candidates), with zero selected-source
state/likelihood differences; five new focused contracts pass. That replay is
not the conditional-SMC transition or a revised production estimator.
The subsequent §§29–30 batch implements ordinary full-history PG and a
separate explicit full-future PGAS candidate, both with exact six-model
conditional updates. Ordinary PG narrowly misses the pilot's frozen CDF gate
(**0.05005**); PGAS passes the pilot and the complete **24/24 + 8/8** short
development screen (worst mean **0.08259 SD**, CDF **0.03125**). All 131,072
retained screen states are independently reconstructed. Original initial-input
movement improves markedly; the option-off replay retains 497,269 existing
values exactly. Both frozen build modes and eight focused CTests pass.
This clears the new candidate's short-history numerical screen only. It is
expensive offline work, capped at 64 frames by its current oracle adapter,
not a bounded live estimator. The exact chronological likelihood/path-storage
adapter in §31 is next; no f512, coverage or realtime promotion follows.
Long-horizon variability and deadline
availability remain separate open gates; held-out F remains sealed.
**Full deadline/availability qualification remains red**.
This is not deadline,
coverage, held-out or production qualification. F remains sealed.
See working-plan §§15–18 for controls, rejected variants and the next batches.

This document does **not** replace the campaign log. It defines the **product
destination** (practical fusion), records what Stages 1–4 actually certified as
**foundation**, and lays out research questions and a phased pathway to close
the gaps. Digests and CTest names below were checked against the tree on
2026-10-19.

**Current correctness repair complete:** read [§13](#13-correctness-repair-after-independent-review--2026-10-19)
before interpreting the historical Stage-1 or smoothing results. Several
experimental implementations did not implement the probability law/algorithm
they claimed. The replacement accounting/exact-joint/worker contracts now pass.
[§14](#14-original-joint-proposal--full-posterior-integration--2026-10-19)
connects the solver to full-target integration. [§15](#15-grouped-diagnostics-and-variance-reduced-integration--2026-10-19)
adds grouped diagnostics and three fixed-budget variance-reduction screens
(20/24, 22/24, 21/24), none a complete accuracy pass. [§16](#16-exact-six-node-measurement-subspace-and-blocked-sampler--2026-10-19)
records exact six-node development-screen clearance, measurement-subspace
algebra, and the blocked-sampler C2 path (chart-aware fix; practical fusion
still not achieved). The frozen L' failure remains unchanged.

**Discipline carried forward from the campaign (non-negotiable):**

- Chronological-first history algebra.
- Numerical completion ≠ trust.
- Resampling / AIS / full-law SMC is **not** the fusion solution (offline
  machinery only).
- Report-locked gates: do not retune digests or Stage-2/3 thresholds after
  seeing results; open **new** stages with predeclared cohorts.
- Confidence / control authority are separate gates from accuracy, cost, and
  worker hostability.

---

## 1. Product goal — practical fusion

**Destination (not yet achieved):** fusion that is useful in practice for
relative navigation / velocity aiding on this hexapod stack—not a separable
offline software proof alone.

### Plain-language acceptance

Practical fusion means all of the following can be stated honestly:

1. **Long-horizon validity** — estimates remain trustworthy over horizons that
   matter for robot use (beyond the four frozen frame-4 histories), including
   drift and missing-data regimes the campaign already treats as hard cases.
2. **Realtime / online use** — an observation-path method runs continuously
   under a declared budget appropriate to its surface (asynchronous observation
   worker vs anything near the control loop), without blocking locomotion or
   hiding lost evidence.
3. **Accuracy sufficient for practice** — errors and distribution shape are
   good enough for the intended use (diagnostics → simulated aid → physical
   shadow → optional aiding), with gates that match that use—not only that a
   short offline probe passed once.
4. **Useful on robot** — outputs can be consumed on a declared surface
   (shadow telemetry first; aiding only if separately qualified) with honest
   confidence/control flags, shared-evidence modeling where required, and no
   silent production authority leak.
5. **Physical path (optional but in-scope for full aiding)** — if physical
   apply-to-estimate is desired, measured timing/noise/correlation replace
   declaration-only contracts and lift `physical_activation_deferred` by
   evidence, not by default flip.

### Measurable gates (targets; finalize in Research phase)

| Dimension | Candidate measurable gate (research may refine numbers) | Must not confuse with |
| --- | --- | --- |
| Long horizon | Predeclared frame-8 then frame-16 (and longer soak if needed) mean/CDF/evidence retention vs frozen references; same discipline as Stage 2 | Frame-4 Stage-2 pass |
| Online cost | Same-binary whole-request **and** incremental/update latency under a declared budget for the chosen surface (e.g. observation-worker deadline ≪ control period; **not** the Stage-3 600 s wall) | Stage-3 offline wall; approximate ConditionalTrajectory 20 ms screen alone |
| Accuracy-for-use | Use-specific error/coverage screens (e.g. height/planar velocity utility) plus retention of chronological mean/CDF/evidence where applicable | ESS / ancestry / slot completion |
| Confidence | Full-joint or explicitly scoped joint reference modeling shared attitude/height/flow/sonar inputs; `confidence_qualified` only after that campaign | Two-state conditional covariance; shadow payload present |
| Control / aiding | Separate `control_qualified` + explicit production wiring RFC; physical fence lift only with measured contracts | Hostability or cost win |
| Integration | Production hashes/defaults intentionally updated; CLI/runtime mutual exclusions preserved; Matrix ToF remains its own plan | “Stages 1–4 complete” as promotion |

**Current readiness vs product goal:** **not practical yet.** Stages 1–4 are a
completed **foundation**. Claiming they already deliver practical fusion would
be dishonest.

---

## 2. Executive summary / readiness verdict

| Question | Verdict |
| --- | --- |
| Separable Stages 1–4 (chronology → accuracy → cost → observation-only worker host) | **PASSED** for the frozen **frame-4** cohort and declared method `sobol2048_shape_preserving` — **foundation only** |
| Practical fusion (long horizon + online + accuracy-for-use + useful on robot) | **Not achieved** — Phase R exited; Phase L **FAILED** (online f16 drift); O/A/I/P remain |
| Phase R (method/architecture research) | **EXITED** 2026-10-19 — hybrid C + shadow-only surface; sobol2048 ≠ f8/16 |
| Phase L (long-horizon qualification) | **FAILED** — f8 pass; f16 drift fail; **no L'' digest**. Reviewed-invalid refinement/RTS/noise-inflation experiments are retired; §13 repairs are not a new accuracy pass. |
| Production fusion / flow defaults / safety authority | **Unchanged** — not promoted |
| Physical optical-flow velocity aiding | **Blocked** (`physical_activation_deferred` when `apply_to_estimate` and not simulated) |
| Confidence / control authority from shadow estimators | **Off** (`approximate_uncertified=true`, `confidence_qualified=false`, `control_qualified=false`) |
| Longer-horizon (frame-8/16) accuracy | **Not certified** by Stages 2–4; prior shape screens already flag difficulty |
| Resampling / AIS / full-law SMC as fusion solution | **Rejected** (retained as offline machinery only) |
| Matrix ToF terrain/fusion | **Out of Stages 1–4** (separate deferred plan) |

**Promotion readiness:** **not ready** for production aiding, `RobotRuntime`
estimator authority, navigation/control use, or live Pi opt-in.

Stages 1–4 completed what they declared. They must not be invalidated by a
“not practical yet” decision. Practical fusion is a **separate destination**
that requires longer-horizon qualification, online/realtime budgets, accuracy-
for-use evidence, shared-evidence / confidence contracts, and an explicit
production wiring change—none of which Stages 1–4 claimed.

---

## 3. Current foundation — what Stages 1–4 proved

Proofs are intentionally separable. Numerical slot completion alone never equals
trust.

| Stage | Question answered | Pass evidence (tree) | Explicit non-claims |
| --- | --- | --- | --- |
| **1 Chronology** | Is time-ordered history algebra exact on the original law? | Prefix innovation identities; conditional motion recursion vs dense batch; short-prefix RBPF vs exhaustive/dense oracles; longer-prefix CSMC ancestor rejuvenation with frozen-early / fixed-lag / hidden-domain negatives | Not accuracy, cost, worker, coverage, physical aiding, or resampling-as-fusion |
| **2 Accuracy** | Do chronological estimators match frozen references under predeclared probes? | Original-innovation means + sobol2048 CDF/evidence on four frozen frame-4 histories; gates mean ≤0.25 ref SD, \|CDF\| ≤0.05, \|Δ log evidence\| ≤0.1 nat; Gaussian chronological baseline still fails h2 (retained control) | Not frame-8/16; not physical confidence; gates must not be retuned |
| **3 Cost** | Does a fixed Stage-2-passing method meet the declared offline wall? | Same-binary whole-request ≤ **600 s**; cost-qualified method `sobol2048_shape_preserving` (max report wall ~1.109 s); Stage-2 retention required | Not control-loop p99 / hard realtime; coupled ~82–88 s mixture oracle is eligible under the wall but is **not** the deployable method |
| **4 Worker** | Can observation-only workers host the cost-qualified method without authority leak? | `ShadowShapePreservingProcessor` hosts sobol2048 on completed short prefixes; live host max **0.701 s ≪ 600 s**; authority flags forced off; production hashes/defaults unchanged | Not `RobotRuntime` wiring; not confidence/control flip; not production opt-in |

**Cohort lock:** Stages 2–4 certify only the **four frozen frame-4**
drift/missing histories and the locked baseline reports (digests in §11).
Expanding the horizon or retuning gates after seeing results would be a new
campaign stage, not an amendment of this pass.

**Method lock:** Stage 3/4 cost-qualified method id is
`sobol2048_shape_preserving` (frozen Sobol grid). The older
`ShadowProcessor` / `ConditionalTrajectory` path remains a separate observation-
only host; it is **not** the Stage-3 cost-qualified method and must not be
promoted as if Stage 4 already selected it.

### What transfers vs what does not

| Transfers to the practical pathway | Does **not** transfer |
| --- | --- |
| Chronological-first algebra and Stage-1 contracts as structural prerequisite | Frame-4 accuracy → frame-8/16 or soak accuracy |
| Report-locked gate discipline and frozen digests as process template | Stage-3 600 s wall → online/realtime readiness |
| Existence of a Stage-2-passing shape-preserving family (`sobol2048`) | sobol2048 scaling or cost at longer horizons (open research) |
| Observation-only shadow host pattern with authority isolation | Confidence/control qualification or production defaults |
| Rejected resampling-as-fusion stance | Any claim that more SMC/AIS closes practical fusion |
| Evidence that mixture oracle (~82–88 s) is offline-only | Automatic need for that oracle online (research decides) |
| Approximate ConditionalTrajectory track as a **candidate** direction with its own ~20 ms p99 screens (historical, incomplete under load) | Treating ConditionalTrajectory shadow as the Stage-4 method |

---

## 4. Gap analysis — foundation → practical fusion

| Gap | Evidence today | Work needed |
| --- | --- | --- |
| **Long horizon** | Stage 2–4 gates are frame-4 only. Prior shape screens: cheaper frame-8 CDFs regress on some histories; all frame-16 fault-history slots exceeded declared budgets in that batch. `ShadowShapePreservingProcessor` may invoke at record counts 4 or 8, but Stage-4 **pass scoring** used frame-4 only. | New predeclared frame-8 → frame-16 (then soak) accuracy cohorts; method may need refinement or replacement |
| **Realtime / online** | Stage 3 wall is **600 s offline**. Live sobol host ~0.7 s clears that wall but is not a control-loop or hard p99 certificate. Approximate smoother had standalone prediction/update-pair p99 ~13–14 ms on a WSL host (prospective 20 ms screen) but missed under parallel load (~22–25 ms); **not** claimed for 5 ms bus loop or Pi. | Declare surface-specific budgets; incremental/online cost screens; contention/soak; decide whether sobol batch-on-prefix can ever meet them |
| **Accuracy-for-use** | Stage-2 mean/CDF/evidence on four short histories. Height-error was the hard axis historically. No use-case screen (e.g. aiding utility, coverage for navigation decisions). | Use-specific probes + horizon retention; keep Gaussian/rejected candidates as controls |
| **Physical / confidence** | `physical_activation_deferred`; timing/noise/gyro correlation declaration-only; shared attitude/height/flow/sonar evidence; two-state covariance conditional, not full-state confidence; observability narrower than sample validity. | Measured physical contracts; joint shared-evidence reference before confidence/navigation; keep proxy labels until then |
| **Integration** | Production hashes/defaults unchanged; Stage 4 forbids `RobotRuntime` wiring as a pass criterion; dual shadow processors (`ConditionalTrajectory` vs sobol2048). | Explicit surface design → packaging → optional RFC for defaults/CLI/runtime; Matrix ToF stays separate |

### Hard blocks (production / confidence / horizon / physical)

#### Production authority and defaults

- Flow velocity aid defaults: `enabled=false`, `apply_to_estimate=false`
  (`hexapod-server/include/sensors/flow_velocity_aid.hpp`).
- Body IMU shadow / sonar height aid likewise default off.
- CLI can enable shadow diagnostics (`--flow-velocity-shadow`) or request
  apply-to-estimate (`--flow-velocity-aid`), but body-IMU shadow **cannot**
  combine with control velocity aiding (`cli_options.cpp`).
- Production sources still match campaign-recorded digests (verified 2026-10-19):
  - `state_fusion.cpp` → `0b5c8ca2757dfd9f1cd6ea4a6f1f09b6a88013db74fd96d5996b7bc965af4e59`
  - `flow_velocity_aid.cpp` → `784180fd31f151135d5265da31a861af147c4d7e9c34f9d42834c556ef1924ef`
- Stage-4 contracts assert `production_fusion_unchanged=true`.

#### Physical aiding fence

```text
if (apply_to_estimate && !view.simulated) → reason "physical_activation_deferred"
```

Simulated-only aid and shadow diagnostics may run under explicit opt-in.
Physical timing, exposure/filter delay, gyro correlation, and overlapping-image
noise remain **declarations / test contracts**, not measured qualifications.

#### Confidence and control off

Shadow payloads publish `approximate_uncertified=true`,
`confidence_qualified=false`, `control_qualified=false`, certificate unavailable.
Stage 4 **requires** these flags to stay off. Flipping them from a cost or
worker win is an explicit fail mode.

#### Rejected resampling-as-fusion

All five finite full-law resampling settings completed numerically and were
**rejected** as complete fusion solutions. Machinery kept for offline comparison.
**More resampling is not the default next promotion step.**

### Soft blocks and process risks

| Soft block | Why it matters |
| --- | --- |
| **Report-locked Stage 2/3** | Horizon expansion needs a **new** predeclared cohort, not silent retune. |
| **Dual shadow processors** | Operators must not treat ConditionalTrajectory hosting as Stage-3/4 method qualification. |
| **Cost wall vs realtime** | 600 s offline ≠ observation-worker deadline ≠ 5 ms control loop. |
| **Shared-evidence gaps** | Full-joint reference must model shared inputs before confidence/navigation promotion. |
| **Mixture oracle residual** | Do not silently reintroduce ~82–88 s oracle as “the” deployable method. |
| **Gaussian baseline still fails Stage 2 on h2** | Retained regression control; do not reopen Stage 1 chronology. |
| **Dirty-tree / no silent production change** | Opt-ins off by default; no live Pi/hardware/firmware activation from software proof alone. |

### Informational fences (working as intended)

- Contact / evidence integrity fixes in `StateFusion` and estimator paths remain
  production-correct fences, not Chronology Stage 1–4 deliverables.
- Observation-only shadow workers cannot acquire control/confidence authority
  by hosting alone.
- CLI rejects incomplete IMU/flow/position shadow combinations.
- Matrix ToF deferred plan is not a substitute for chronology or practical
  fusion qualification.

---

## 5. Research phase — answer before locking the deployable method

**Do not commit** to a single deployable architecture (keep sobol2048 as-is vs
approximate online method vs truncated horizon vs hybrid) until the questions
below have decision-quality evidence. Research experiments should be
predeclared, same-binary where cost matters, and report-locked when used as
gates.

### Open research questions

1. **Does `sobol2048_shape_preserving` scale to frame-8 / frame-16** under
   Stage-2-style mean/CDF/evidence gates without raising budgets or shrinking
   the cohort? Prior shape screens suggest frame-8 CDF regression and frame-16
   capacity/budget pressure—confirm or refute with a **new** locked cohort.
2. **What realtime budget is realistic** for the intended surface?
   - Observation-only async worker (historical candidate: ~20 ms p99 class for
     approximate updates—incomplete under contention; not Pi-qualified).
   - Explicit exclusion from the **5 ms** control / bus loop (campaign stance).
   - Whole-prefix sobol ~0.7–1.1 s may be fine for infrequent shadow recompute
     and fatal for continuous online aiding—decide which product surface is
     actually required.
3. **Is the mixture moment oracle needed online?** Stage 2 historically coupled
   ~82–88 s oracle means with ~1 s sobol CDFs; Stage 3 selected sobol-alone as
   cost-qualified. For longer horizons, do sobol means retain accuracy, or is
   an oracle / surrogate still required offline only?
4. **Shadow-only vs aiding path:** is the first useful product shadow telemetry
   with authority off, simulated apply-to-estimate, or physical aiding? Scope
   drives budget and confidence requirements.
5. **Horizon truncation / fixed-lag:** can a bounded lag preserve practical
   accuracy while meeting online cost, or does long-horizon validity require
   full-prefix (or growing) recomputation?
6. **Approximate online method** (`ConditionalTrajectory` / Gaussian-sum
   fixed-lag track): can it meet accuracy-for-use and chronological retention
   at longer horizons without being mislabeled as the Stage-4 sobol method?
7. **Joint confidence necessity:** for the chosen surface, when is a
   full-joint shared-evidence reference mandatory vs explicitly scoped
   conditional diagnostics?
8. **Hardware target:** WSL desktop timings are not Pi qualification; what
   host is in scope for “realtime enough”?

### Suggested research experiments (order flexible; declare gates first)

| Experiment | Decision it unlocks | Status (2026-10-19) |
| --- | --- | --- |
| R1. Predeclared frame-8 accuracy screen for sobol2048 (+ controls) | Keep/refine sobol vs need alternate method | **Done (refuse)** — all 4/4 frame-8 sobol2048 slots `capacity_refused` |
| R2. Frame-16 accuracy / capacity screen (or honest refusal accounting) | Whether long-horizon sobol is viable | **Done (refuse)** — all 4/4 sobol2048 + all frame-16 rules refused |
| R3. Incremental vs whole-prefix cost profile at frame-4/8/16 | Whether online sobol is structurally possible | **Done (partial)** — frame-4 whole-prefix ~1.04–1.11 s; f8/16 N/A (refused) |
| R4. Declare observation-worker budget; soak + contention screen | Realtime surface realism | **Budget class declared**; soak/contention remain Phase O |
| R5. Approximate fixed-lag accuracy retention vs Stage-2-style probes on same cohort | Whether approximate track is a peer candidate | **Shortlisted as primary online**; accuracy retention = Phase L/A |
| R6. Shared-evidence gap inventory scoped to chosen surface | Confidence campaign scope | **Scoped deferred** for shadow-only first surface |
| R7. Use-case accuracy probes (e.g. height/planar velocity utility) | Accuracy-for-use gates | **Deferred to Phase A** |

### Phase R findings (2026-10-19) — cited evidence

Harness: `relative_navigation_phase_r_research_contracts` (pins shape-candidate
digest `ace7feae…a3d59f`). Stage-2/3/4 gates **not** retuned. Live host
structural check: `evaluateSobol2048ShapePreserving` on an 8×`RawRetained`
prefix returns `capacity_refused`.

| Finding | Evidence |
| --- | --- |
| **sobol2048 does not scale to frame-8** | Frozen report: h0–h3 frame-8 all `capacity_refused` (`conditional_output_state_budget`; planned states 786432–3145728 ≫ locked 300000) |
| **sobol2048 does not scale to frame-16** | Frozen report: all 4 slots `capacity_refused` (`exhaustive_fault_capacity`; raw 10–16) |
| **Entire frame-16 shape family refused** | 24/24 frame-16 slots capacity_refused (denominator intact; no cohort shrink) |
| **Frame-4 sobol2048 cost band unchanged** | Completions total_s max **1.109 s**, min **1.042 s** (same ~1 s kernel as Stage 3) |
| **Cheaper sobol128 completed frame-8** | 4/4 completed; mean≤0.25 and \|CDF\|≤0.05 hold **informationally** vs Stage-2-style numbers; evidence oracle absent; **not** a Phase-L pass (seen in research; L opens unscored) |
| **Campaign CDF “regression” nuance** | Prior note (sobol128 f8 vs chronological CDF on h0/h2) stands as distribution-shape caution; absolute Stage-2-style CDF gate is still met by sobol128 f8 — do not over-read as L qualification |

Capacity math (locked budget 300000, formula `6 × points × 2^raw`):

| Horizon | raw | points | states | Hostable? |
| --- | ---: | ---: | ---: | --- |
| frame-4 | 4 | 2048 | 196608 | yes |
| frame-8 missing | 6 | 2048 | 786432 | **no** |
| frame-8 drift | 8 | 2048 | 3145728 | **no** |
| frame-8 drift | 8 | 128 | 196608 | yes (cheaper rule only) |
| frame-16 | ≥10 | any declared | ≫ budget or raw>8 | **no** |

### Written answers to §5 research questions

1. **Does sobol2048 scale to frame-8/16 under Stage-2-style gates without raising budgets?**  
   **No.** It never reaches accuracy scoring at those horizons under the locked
   capacity budget. Raising the budget or dropping refused slots is forbidden.

2. **What realtime budget is realistic for the intended surface?**  
   - **Surface:** observation-only async **shadow telemetry** (not 5 ms control loop).  
   - **sobol2048 whole-prefix ~1.0–1.1 s (frame-4):** acceptable only as
     **infrequent / offline oracle** recompute — not continuous online aiding.  
   - **Approximate track:** historical WSL standalone prediction/update-pair p99
     ~13–14 ms (prospective ~20 ms class); **missed under parallel load**
     (~22–25 ms); **not Pi-qualified**. Phase O must declare and meet a
     surface budget (candidate class: tens of ms p99 on the research host)
     with soak/contention — not the Stage-3 600 s wall.

3. **Is the mixture moment oracle needed online?**  
   **No** for deployable online path. Stage 3 already selected sobol-alone for
   frame-4 cost; at longer horizons sobol2048 cannot run under capacity.
   Mixture ~82–88 s oracle remains **offline-only**. Frame-8 cheaper-rule
   evidence vs oracle was not available in the frozen shape report.

4. **Shadow-only vs aiding path (first useful surface)?**  
   **Shadow telemetry with authority off** (`approximate_uncertified=true`,
   `confidence_qualified=false`, `control_qualified=false`). Simulated
   apply-to-estimate and physical aiding stay later (I / P).

5. **Horizon truncation / fixed-lag?**  
   **Required direction** for practical long-horizon + online: full-prefix
   sobol2048 cannot host frame-8/16 under locked capacity. Truncation /
   fixed-lag / sliding prefix must prove accuracy-for-use in Phases L/A —
   not assumed from this capacity result alone.

6. **Approximate online method role?**  
   **Primary online method shortlist:** approximate `ConditionalTrajectory` /
   fixed-lag track. Explicitly **not** the Stage-3/4 cost-qualified method.
   Needs own L/O/A campaigns. Peer to offline cheaper-Sobol shortlist, not a
   silent Stage-4 substitute.

7. **Joint confidence necessity for chosen surface?**  
   For **shadow-only** first delivery: full-joint shared-evidence reference is
   **not** blocking for shipping diagnostics labels; confidence/control stay
   false. Full-joint (or explicitly scoped joint) inventory becomes blocking
   before any `confidence_qualified` / navigation claim (Phase A).

8. **Hardware target?**  
   Phase R/L/O research screens: **WSL/desktop** host timings. **Pi / robot
   host** is a separate later qualification; WSL p99 must not be claimed as Pi.

### Phase R architecture lock (exit)

| Decision | Lock |
| --- | --- |
| Primary online method | `approximate_conditional_trajectory_fixed_lag` (to qualify in L/O/A) |
| sobol2048 role | Offline / infrequent **frame-4-class** shadow oracle comparator — **not** continuous online; **not** frame-8/16 deployable under locked capacity |
| Offline longer-horizon shape shortlist | `sobol128` then `sobol512` where capacity allows; refusals stay in denominator |
| Hybrid | sobol infrequent oracle **+** approximate online (Direction **C**) |
| First useful product surface | Shadow telemetry, authority off (Direction **F**) |
| Rejected as next cure | Resampling/AIS revival (G); raising 300000 budget to “pass” sobol2048 |

**Phase R status: EXITED** (2026-10-19). Remaining unknowns that do **not**
block R exit: approximate accuracy retention at f8/16 (→ L/A), observation-
worker soak/contention under a numeric p99 (→ O), use-case probes (→ A),
measured physical contracts (→ P if claimed).

### Decision criteria (examples) — applied

- sobol2048 failed frame-8/16 **by capacity** under locked gates → advance
  approximate/truncated + cheaper-Sobol shortlist; **do not** retune Stage-2
  frame-4 gates or raise the 300000 budget.
- Frame-4 sobol cost ~1 s cannot meet continuous observation-worker tens-of-ms
  class → sobol = offline/infrequent; approximate = online candidate.
- Shadow-only first surface → confidence/control/physical remain deferred;
  long-horizon + online honesty still required for that surface.

---

## 6. Pathway — research → practical fusion

```text
[Done] Stages 1–4 software foundation (frame-4, sobol2048, shadow host, authority off)
          │
          ▼
Phase R   Research (method/architecture selection; open questions in §5)
          │
          ▼
Phase L   Long-horizon qualification (predeclared frame-8 → frame-16 → soak)
          │
          ▼
Phase O   Online / realtime qualification (surface-specific budgets)
          │
          ▼
Phase A   Accuracy-for-use + joint confidence (authority still off until gates pass)
          │
          ▼
Phase I   Controlled integration (packaging, telemetry, optional simulated aid)
          │
          ▼
Phase P   (Optional) Physical aiding qualification + limited rollout
```

Phases L/O/A may overlap in engineering work but **exit criteria are
separable**—do not collapse them into “ran longer and seemed fine.”

### Phase R — Research (exit before locking deployable method)

| Exit criterion | Notes | Status |
| --- | --- | --- |
| Written answers to §5 questions with cited experiments | No fake certainty | **Met** (§5 Phase R findings) |
| Chosen primary online method + role of sobol (online / offline / hybrid) | May be “sobol shadow infrequent + approximate online” | **Met** — hybrid C lock above |
| Declared product surface for first useful delivery | Shadow-only vs sim-aid vs physical track | **Met** — shadow telemetry, authority off |
| Predeclared gate tables for Phases L/O/A | Locked before scored runs | **Met** — tables below; code: `relative_navigation_phase_l_horizon.hpp` |

### Phase L — Long-horizon qualification

**Rescored 2026-10-19 (L') — FAILED**
(`phase_l_failed_approximate_frame16_accuracy`).

Gates unchanged from Phase-R lock. Capacity budget **not** raised. Stages 1–4
digests/gates untouched. Authority flags remain off.

| Artifact | sha256 |
| --- | --- |
| L' cohort (scored) `fusion-phase-l-horizon-report-2026-10-19-02.json` | `cf65ab4cb7f20d84b2d9b0dc0d978d1097b408585798b8c51de13226e763057a` |
| L predecessor (audit) `fusion-phase-l-horizon-report-2026-10-19-01.json` | `67ece5eb78a86c39d6f0e6f852593d60642f62824bed4337eb121cf38b584058` |

#### Diagnosis (why ConditionalTrajectory approximate missed gates)

`approximate_conditional_trajectory_fixed_lag` used a flattened `Node` prior and
**dropped `SharedInputScenario` continuous-input errors** (gyro/height/attitude
walk) that `ContinuousInputTrajectory` retains. Against the collapsed reference,
that produced ~0.23–0.41 mean/ref SD and ~0.11–0.19 CDF at f8/f16. Raising knot
count alone does not fix a missing continuous-input law. Chronology discipline
preserved: L' still uses time-ordered plan→predict→update.

#### L' online method change (documented)

| Field | Value |
| --- | --- |
| Rejected predecessor | `approximate_conditional_trajectory_fixed_lag` |
| L' online method | `continuous_input_chronological_prefix_horizon` |
| Truncation | `maximum_knots = scored prefix` (8 or 16); not a sobol capacity raise |
| Offline shortlist | unchanged (sobol128→512 where capacity allows) |

| Predeclared gate (locked; not retuned) | Value |
| --- | --- |
| `max_mean_reference_sd` | 0.25 |
| `max_truth_cdf_difference` | 0.05 |
| `max_log_evidence_nat` | 0.1 (when oracle declared) |
| Locked conditional-output state budget | 300000 |
| Capacity refusals in denominator | required |

| Exit criterion | L' result |
| --- | --- |
| Frame-8 offline shortlist | **PASS** (8/8 denom) |
| Frame-8 online (L' chronological) | **PASS** (4/4; worst mean **0.190**, CDF **0.043**) |
| Frame-16 offline shortlist | **capacity_refused** all 8 (documented) |
| Frame-16 online (L' chronological) | **FAIL** 2/4 — drift h0/h1 miss gates; missing h2/h3 pass |
| Overall Phase L | **FAIL** — f16 drift online accuracy open |

#### L' online numbers (15-axis mixture CDF vs collapsed reference)

| Slot | mean/ref SD | \|CDF\| | wall s | gate |
| --- | ---: | ---: | ---: | --- |
| h0-drift-f8 | 0.055 | 0.016 | ~0.28 | pass |
| h1-drift-f8 | 0.084 | 0.037 | ~0.28 | pass |
| h2-missing-f8 | 0.190 | 0.043 | ~0.17 | pass |
| h3-missing-f8 | 0.119 | 0.037 | ~0.17 | pass |
| h0-drift-f16 | **0.368** | **0.153** | ~2.9 | **fail** (height_error / px) |
| h1-drift-f16 | 0.141 | **0.063** | ~2.9 | **fail** (height_error CDF) |
| h2-missing-f16 | 0.140 | 0.040 | ~2.1 | pass |
| h3-missing-f16 | 0.070 | 0.018 | ~2.1 | pass |

**Interpretation:** hybrid-C offline + chronological online clears **frame-8**.
Frame-16 **drift** chronological retention vs the collapsed reference remains
the blocker (height_error historically hard). Not a budget/authority issue.

#### f16 drift diagnosis (post-L' ablation, 2026-10-19) — no L'' exit

Locked gates unchanged (`mean≤0.25`, `|CDF|≤0.05`). Budget **not** raised.
Authority flags remain off. **No new cohort digest** — scored online method
remains L' `continuous_input_chronological_prefix_horizon` (single-linearization
`matchedCandidateSettings(false)`, `maximum_knots=prefix`). Experimental
patches (IEKF / progressive chart) were **reverted**; they are not in the
scored binary.

**1. Truncation is not the L' failure mode**

On the **scored** single-linearization path, `maximum_knots ∈ {4,8,12,16}`
produces **bit-identical** h0/h1 f16 scores (h0 `0.367504/0.153129`, h1
`0.141017/0.062511`). Pair capture windows only need the last few knots for
`imageAt`; with `maximum_knots=prefix` at f16 the filter never truncates
during the scored run. Raising knot count alone cannot clear L' f16 drift.

**2. Axis breakdown (L' scored binary)**

| Slot | Worst mean axis | Worst CDF axis | Gate |
| --- | --- | --- | --- |
| h0-drift-f16 | height_error (`0.368`) | px (`0.153`) | fail |
| h1-drift-f16 | height_error (`0.141`) | height_error (`0.063`) | fail (CDF) |
| h2/h3-missing-f16 | — | — | pass (unchanged) |

**3. Method family that moves the frontier (not yet L'')**

`joint_input_chart + cubature_measurement` (domain-safe chart) **does** make
prefix knot retention matter slightly and improves absolute errors, and it
**preserves f8** under locked gates (spot-check: h0-f8 `0.022/0.011`, h1-f8
`0.075/0.035`). At f16 it is still short of a dual-seed pass without process-
noise retuning that trades one history for the other.

| Config (f16 drift, knots=prefix) | h0 mean/CDF | h1 mean/CDF | both? |
| --- | ---: | ---: | --- |
| L' single (scored) | 0.368 / 0.153 | 0.141 / 0.063 | no |
| joint+cubature (walk×1, accel 0.05) | 0.285 / 0.107 | 0.133 / 0.055 | no |
| joint+cubature walk×0.60 | **0.145 / 0.050** pass | 0.137 / **0.060** | no |
| joint+cubature walk×0.70 | 0.186 / 0.067 | **0.114 / 0.050** pass | no |
| Best near-miss `j+w0.600+a0.050` | pass | CDF miss **+0.010** | no |
| chart-meas (no joint) | 0.275 / 0.103 | 0.160 / 0.072 | no |
| walk×0.5 (no chart) | ~0.153 / 0.051 | worse vs baseline | no |
| accel 0.06 (no chart) | ~pass h0 | destroys h1 | no |

**Pareto:** lowering walk / raising accel clears **h0** and breaks **h1**; the
reverse clears **h1** and breaks **h0**. Dense joint×walk×accel and
walk×height×pitch loading searches found **no** point with both seeds under
locked gates (best total slack ≈ **0.010**, always one CDF over). Fault
mixture is required for h1 (`faults.probability=0` → h1 ~2.3 mean / 0.58 CDF).

**4. Rejected this slice (do not promote)**

| Attempt | Result |
| --- | --- |
| Knot / truncation retune on L' single path | No effect (identical scores) |
| Global walk or accel scale as sole “fix” | Seed-vs-seed Pareto; not a dual pass |
| Progressive chart-space update **without** cubature | Regressed h0 (~0.361/0.150) |
| IEKF / iterated cubature about moving center | Severe regress (h0~0.68, h1~1.9); **reverted** |
| Gate retune / 300k raise / authority flip | Forbidden; not attempted |
| Post-hoc prefix refine (mean-only / full-P, LM-damped) | Helps h0 mean; breaks h1/missing/f8 — not L'' |
| Freeze L'' + rescore | **Blocked** — no dual-seed clearing method |

**5. Why this is approximation quality, not missing process law**

`matchedCandidateSettings` walk density matches `driftLoading` used by the
generative fixture and by the collapsed reference’s `LatentTrajectory`. The
gap is sequential linearized / single-shot chart inference vs the batch
collapsed reference over 16 frames—especially height/pitch coupling—not a
missing continuous-input term (that was the L→L' fix).

#### L'' research round (2026-10-19 evening) — still no digest

Sources consulted (ideas, not adopted as scored method):

| Source | Idea taken |
| --- | --- |
| Bell (1994), *The Iterated Kalman Smoother as a Gauss–Newton Method* (SIAM J. Optim.) | IEKS ≡ batch GN; iterate linearize → smooth |
| Särkkä & Svensson, *Levenberg–Marquardt and line-search extended Kalman smoothers* | LM / line-search damping when plain IEKS/IEKF diverges |
| García-Fernández et al. / IPLS literature (ICASSP 2021 parallel IEKS/IPLS) | Posterior linearization iteration family |
| Arasaratnam–Haykin CKF / iterated CKF | Cubature measurement update already in joint+cubature path |
| RI-BLS / batch multiple linearization (Sensors 2025 PMC12736558) | Full-horizon re-linearized forward+backward vs recursive IEKF |

**Implemented research API** (not scored): `ContinuousInputTrajectory::refinePrefixBatch(sweeps, lambda, mean_only)` — post-hoc IEKS-style re-linearization of committed raw packets on the frozen knot grid (physical FD; LM via inflated R; backtracking; skip packets whose `start_us` fell off the retained prefix).

**Correction to truncation note:** with `maximum_knots = steps` and an initial knot at t0, f16 **does** drop the earliest knot when the 17th knot arrives. That does **not** change L' single-path scores (still identical across knot caps), but it **does** mean post-hoc refine cannot re-image the earliest packets unless they are skipped (implemented) or the knot cap is raised above the contract max of 16.

**L'' candidate outcomes under locked gates (no walk/accel retune):**

| Candidate | h0-f16 | h1-f16 | f8 drift | Dual f16? |
| --- | ---: | ---: | --- | --- |
| joint+cubature forward only | 0.285 / 0.107 | 0.133 / 0.055 | pass | no |
| + mean-only refine ×1 (λ=0) | 0.252 / 0.089 | 0.310 / 0.128 | h1 fail | no |
| + mean-only refine ×4 | 0.248 / 0.085 | 0.594 / 0.232 | h1 fail | no |
| + full mean+P refine ×1 (λ=0..2) | ~0.22–0.23 / ~0.10 | 0.42–0.90 / worse | h1 fail | no |
| Earlier in-filter IEKF cubature | severe regress | severe regress | — | no (reverted) |

**Interpretation:** post-hoc measurement re-linearization on the forward posterior (mean-only or Joseph-P) moves **h0** toward the mean gate but **destroys h1/missing calibration** and often f8 h1. Scored binary remains **L'**; **no L'' digest frozen**.

#### True IEKS / LM-IEKS round (2026-10-19 night) — still no digest

Sources (implemented against):

| Source | Role |
| --- | --- |
| Bell (1994), *The Iterated Kalman Smoother as a Gauss–Newton Method* | Outer GN: re-linearize → re-filter about previous trajectory |
| Särkkä & Svensson, *Levenberg–Marquardt and line-search extended Kalman smoothers* | Inflated R (`ieks_measurement_lambda`); soft path blend as line-search |
| Angle-wrap practice (EKF yaw / residual folding) | Yaw state deltas via `principalAngleRad` in Bell residual / process |

**Implemented (research; scored path unchanged):**

- `ContinuousInputSettings::maximum_knots` contract raised **4…32** (prefix+origin for f16 = 17; ≠ sobol budget).
- `ContinuousInputTrajectory::setIeksPath(path, process_relin, path_blend)` — full previous joint mean; append/apply take knot-prefix + trailing gain (not naive left `n`-slice).
- Bell IEKF measurement update: `y − h(x*) − H(x − x*)` with optional LM `R←(1+λ)R`.
- Process linearization about `x*` when `process_relin` (meas-only ablation available).
- Multi-pass runner in `test_relative_navigation_phase_l_approximate` (`--ieks-outer`, `--ieks-lambda`, `--path-blend`, `--meas-only`, `--joint-cubature`, `--dominant-path`).
- Default probe flags: `--ieks-outer 0` ⇒ method string stays `continuous_input_chronological_prefix_horizon` (L'); no new digest.

**Locked-gate outcomes (no walk/accel retune; knots = prefix+origin):**

| Candidate | h0-f16 | h1-f16 | f8 drift | Dual f16? |
| --- | ---: | ---: | --- | --- |
| L' single / IEKS outer=0 | 0.368 / 0.153 | 0.141 / 0.063 | pass | no |
| joint+cubature outer=0 | 0.285 / 0.107 | 0.132 / 0.055 | pass | no |
| Full Bell IEKS outer≥1 (blend=1) | ~1.36 / ~0.51 | ~1.17 / ~0.35 | fail | no |
| Soft IEKS meas-only blend=0.10 | 0.444 / 0.174 | **0.076 / 0.030** pass | h1-f8 fail | no |
| Soft IEKS blend=0.05 | 0.405 / 0.164 | **0.104 / 0.047** pass | — | no |
| Soft + joint blend=0.10 | 0.441 / 0.173 | **0.075 / 0.031** pass | — | no |

**Diagnosis:** true joint-state IEKS is wired and numerically live (Bell-about-prior matches L' bit-for-bit; full path re-lin moves scores). Full-strength outer iterations **diverge** on this mixture/yaw model. Soft path-blend / LM clears **h1** and **worsens h0** — the **reverse** of post-hoc `refinePrefixBatch` (which helped h0, broke h1). joint+cubature remains the best dual near-miss (h1 CDF slack ≈ **0.005**). No schedule clears both f16 drift seeds while preserving f8. **No L'' digest**; Phase L stays **FAILED**; Phase O **not** opened.

#### IPLS / height-local round (2026-10-19 night) — still no digest

Sources:

| Source | Role |
| --- | --- |
| García-Fernández, Svensson, Särkkä — *Iterated Posterior Linearization Smoother* (IEEE TAC) | Linearize about posterior, iterate |
| García-Fernández et al. — *Posterior Linearization Filter* | IPLF measurement iteration |
| Practical note | Full-rank cubature SLR at joint dim ~200 is intractable offline → FD Jacobian IPLF |

**Implemented (research; scored path unchanged):**

- `ContinuousInputTrajectory::refinePrefixIpls(sweeps, inner, height_local, update_cov, nonheight_gain, step_scale)` — per-component, per committed raw factor: iterate FD linearization about current posterior mean, Bell residual vs factor prior, optional height/roll/pitch(+bias)-only mean steps, global `step_scale` damping.
- Probe flags: `--ipls-sweeps`, `--ipls-inner`, `--ipls-height-local`, `--ipls-step-scale`, `--ipls-nonheight-gain`, `--ipls-update-cov` (with `--joint-cubature` forward).
- Default remains `--ieks-outer 0` / `--ipls-sweeps 0` ⇒ L' method string; **no new digest**.

**Locked-gate outcomes (joint+cubature forward unless noted; knots = prefix+origin):**

| Candidate | h0-f16 | h1-f16 | f8 drift | Dual f16? |
| --- | ---: | ---: | --- | --- |
| joint+cubature only | 0.285 / 0.107 (CDF@px) | 0.132 / 0.055 | pass | no |
| IPLS ×1 full (step=1) | 0.257 / 0.088 | 0.351 / 0.100 | — | no (h1 destroyed) |
| IPLS ×1 step=0.50 | **0.235 / 0.082** mean pass | 0.172 / 0.068 | — | no |
| IPLS ×1 step=0.25 | **0.247 / 0.088** (CDF@px) | 0.132 / **0.054** (CDF@yaw) | **pass** | no |
| IPLS ×1 step=0.20 | 0.253 / 0.091 | 0.132 / 0.055 | **pass** | no |
| Height-local step=0.20 | **0.198** / 0.107 (CDF@px unchanged) | 0.138 / 0.055 | — | no |
| Soft IEKS blend=0.05 + joint | 0.404 / 0.163 | **0.104 / 0.047** pass | — | no |
| Soft IEKS + IPLS combo | mid regress both | mid regress both | — | no |

**Diagnosis:** FD-IPLS on the joint posterior reproduces the **post-hoc refine Pareto** (helps h0, breaks or stalls h1). Height-local clears h0 **mean** (height_error) but leaves h0 **CDF@px** untouched (~0.107). Soft IEKS remains the only family that clears h1 and worsens h0. Best dual near-miss under locked gates is still ~**0.004** h1 CDF slack with h0 CDF open (IPLS step≈0.25 or bare joint+cubature). **No L'' digest**; Phase L **FAILED**; Phase O **not** opened.

#### Component-wise chronological RTS — **PAUSED** mid-slice (2026-10-19 user pause)

**Status:** research APIs landed and partially scored; **not** a dual-seed clearance; **not** a formal hard-blocker closeout (user paused before finishing h1 matrix / f8 retention / dual gate verdict). Scored cohort method remains **L'** (`continuous_input_chronological_prefix_horizon`, digest `cf65ab4c…057a`). **No L'' freeze.** Phase O **not** opened. Gates/budgets/authority **unchanged**.

**Sources:**

| Source | Role |
| --- | --- |
| Rauch–Tung–Striebel (1965) | Backward smoother `G = P_f Fᵀ P_pred⁻¹` on newest-knot marginals |
| Särkkä, *Bayesian Filtering and Smoothing* (RTS chapter) | Chronological filter→smoother structure |
| Bell / LM-IEKS (prior slice) | Re-filter about RTS-smoothed joint path (final-time RTS marginal ≡ filter) |

**Implemented (research; opt-in only — unused by default scored path):**

- Forward recording: per-window predicted/filtered newest-knot `(m,P)` + knot transition `F` (`enableRtsRecording`, flush snapshots).
- `smoothPrefixRts(component_wise, mean_only=true)` — per-node RTS chains (or mixture chain); ridge Cholesky on gain solve; rebuilds `rtsSmoothedJointPath()` = concatenated smoothed knot blocks + trailing mixture gain.
- Probe: `--rts` / `--rts-component-wise` / `--rts-mixture` ⇒ method `continuous_input_rts_prefix_horizon`; when RTS is on and `--ieks-outer` omitted, forces one IEKS re-filter about the smoothed path (`rts_refilter_about_smoothed_path`).
- Defaults unchanged: no `--rts`, `--ieks-outer 0`, `--ipls-sweeps 0` ⇒ L' method string.
- Artifacts (host scratch, not pinned): `/tmp/rts-eval-20261019/`.

**Design note (why re-filter):** RTS at the final knot equals the forward filter, so scoring the final posterior without a second pass is a no-op. The evaluated candidate is **RTS path → Bell/soft IEKS re-filter** (optional IPLS on final pass).

**Partial locked-gate outcomes (paused; max mean/CDF over 15 axes; gates mean≤0.25, \|CDF\|≤0.05):**

| Candidate (h0-f16 unless noted) | max mean / max CDF | vs joint+cubature | Notes |
| --- | ---: | --- | --- |
| L' baseline | 0.368 / 0.153 | worse | scored method |
| joint+cubature only | **0.285 / 0.107** | — | still best h0 near-miss |
| RTS→IEKS full blend=1 (cw or mix, ±JC) | ~0.93–0.95 / ~0.37 | much worse | diverges like full Bell IEKS |
| JC+RTS-cw blend=0.02 | 0.377 / 0.155 | worse than JC | soft RTS path hurts h0 |
| JC+RTS-cw blend=0.05 | 0.392 / 0.158 | worse | |
| JC+RTS-mix blend=0.05 | 0.392 / 0.158 | worse | ≈ component-wise |
| JC+RTS-cw blend=0.05 + λ=0.05 | 0.391 / 0.159 | worse | |
| JC+RTS-cw blend=0.05 + IPLS step=0.25 | 0.360 / 0.143 | worse than JC | still open |
| h1 L' | 0.141 / 0.063 | — | fail CDF |
| h1 joint+cubature | 0.132 / 0.055 | — | ~0.005 CDF slack |
| h1 JC+soft IEKS blend=0.05 (no RTS) | **0.104 / 0.047** | clears h1 | prior reverse-Pareto |
| h1 JC+RTS-cw blend=0.05 | 0.114 / 0.051 | **does not clear** CDF | incomplete vs soft IEKS |
| h1 other blends / f8 / dual matrix | — | — | **not finished** (pause; empty `h1_rts_b02` artifact) |

**Incomplete diagnosis (do not treat as hard-blocker closeout):** RTS→IEKS behaves like another **path-seeded soft IEKS** family: full blend diverges; soft blend on h0 **regresses** vs bare joint+cubature; the one completed soft RTS h1 cell is **worse** than soft IEKS without RTS and still misses the CDF gate. Dual f16 + f8 retention under RTS **not** closed. Formal **hard user blocker** options (new method class / scoped gate policy / f8-only interim) remain the planned escalation **after** resume finishes the missing dual/f8 cells — or user may escalate now from this partial evidence.

**Paused next slice (exact resume):**

1. Finish dual matrix: JC±RTS (cw/mix) × blends {0.02,0.05,0.10} + soft-IEKS control on **both** h0/h1-f16; then f8 drift retention for any dual-near candidate.
2. If still no dual clear without walk/accel/gate change → document **hard user blocker** with explicit options (do not retune unilaterally).
3. Only if dual f16 + f8 clear → freeze L'' digest then Phase O. Do **not** raise 300000; do **not** flip confidence/control.

### Phase O — Online / realtime qualification

| Predeclared budget class (locked at R exit; numeric p99 finalized at O open) | Notes |
| --- | --- |
| Surface | Observation-only async shadow worker |
| Exclude | 5 ms control / bus loop (unless separately proven later) |
| sobol2048 | Not in continuous online budget path |
| Approximate online candidate class | Tens-of-ms p99 on research host; soak + contention required |
| Not acceptable as O proof | Stage-3 600 s wall; frame-4 sobol ~1 s host alone |

| Exit criterion | Notes |
| --- | --- |
| Declared budget for the chosen surface published and met (same-binary) | Not 600 s wall |
| Incremental/update + whole-request profiles recorded | Contention/soak included |
| Explicit non-claim: not in 5 ms control loop unless separately proven | Preserve campaign stance |
| Stage-L accuracy retention under the online schedule | Cost win that loses L is fail |

### Phase A — Accuracy-for-use / joint confidence

| Predeclared scope (shadow-only first surface) | Notes |
| --- | --- |
| Use probes | Height / planar velocity utility screens (to be detailed at A open) |
| Shared-evidence | Full-joint **not** required to keep shadow labels; **required** before confidence flip |
| Authority | `confidence_qualified` / `control_qualified` remain false until separate campaigns |

| Exit criterion | Notes |
| --- | --- |
| Use-specific probes pass for the chosen surface | Beyond short CDF-only |
| Shared-evidence / joint reference scope closed for that surface | Or explicitly scoped conditional diagnostics with labels |
| `confidence_qualified` remains false until confidence campaign passes | Separate gate |
| `control_qualified` remains false until control campaign passes | Separate gate |

### Phase I — Controlled integration

| Exit criterion | Notes |
| --- | --- |
| Observation worker packaging outside test-local-only types as needed | Still authority-honest |
| Telemetry / replay comparison for operators | Dual-processor confusion documented away |
| Optional simulated apply-to-estimate under explicit opt-in | Not physical lift |
| Production RFC if defaults/CLI/`RobotRuntime` change | Hash fences updated intentionally |
| Config/docs updated per AGENTS.md | Reviewable change |

### Phase P — Optional physical aiding

| Exit criterion | Notes |
| --- | --- |
| Measured flow exposure/filter delay, gyro correlation, overlapping-image noise | Replace declarations |
| Authenticated mapped body IMU ingress and physical sign/scale/timing | As required by surface |
| Lift `physical_activation_deferred` only after certificates | Limited rollout, defaults still cautious |

**Phase R exited; Phase L' rescored and FAILED 2026-10-19** (f8 online fixed;
f16 drift open). IEKS + IPLS/height-local: reverse Pareto (h0↔h1). Chronological
RTS research **PAUSED** mid-slice: APIs opt-in; partial scores show RTS→IEKS
does not beat joint+cubature on h0; dual/f8 matrix unfinished; **no hard-blocker
closeout yet**; **no L'' digest**. Resume at dual RTS matrix or escalate blocker.
Phase O remains predeclared only.

**Skip ahead only** for a diagnostics-only documentation stance that does not
claim practical fusion—and document non-claims clearly.

Parallel optional track: Matrix ToF under its own plan; retain frozen original
histories as controls. Not on the critical path for practical flow/height
fusion.

---

## 7. Possible directions (research decides; plan does not fake certainty)

| Direction | Upside | Tradeoff / risk |
| --- | --- | --- |
| **A. Keep/refine sobol2048 path** | Stage-2/3/4 foundation; ~1 s kernel vs ~82–88 s oracle on frame-4 | May fail or refuse at frame-8/16; ~0.7 s host may be too slow for continuous online |
| **B. Approximate online method** (ConditionalTrajectory / fixed-lag Gaussian-sum) | Historical ~20 ms-class screens; bounded storage; already in `ShadowProcessor` | Not Stage-3/4 cost-qualified method; approximate_uncertified; needs own accuracy-for-use campaign |
| **C. Hybrid** — sobol as infrequent/oracle shadow; approximate for online | Honest roles; uses strengths of both | Operational complexity; dual-processor confusion risk |
| **D. Horizon truncation / fixed-lag / sliding prefix** | Bounds cost growth | May break long-horizon validity; must prove accuracy-for-use at lag |
| **E. Simulated-only apply-to-estimate (physics-sim)** | Exercises apply path without physical lift | Easy to over-read as “fusion live” |
| **F. Stay shadow-only longer** | Preserves production fences while Phases L/O/A run | No user-visible aiding |
| **G. Full-law SMC / resampling revival** | Offline exploration diagnostics | Explicitly rejected as fusion solution; not default next step |
| **H. Matrix ToF geometry aiding** | Potential terrain/obstacle information | Campaign OOS; does not fix chronology, horizon, or confidence alone |
| **I. Ship locomotion without fusion promotion** | Honest interim product stance | Leaves flow/height aiding unrealized |

**Phase R lock:** Direction **C** (hybrid) + product posture **F** (shadow-only).
sobol2048 alone (**A**) is **not** viable at frame-8/16 under locked capacity;
approximate (**B**) is the primary online shortlist; do not promote **G**.

---

## 8. Non-goals / rejected paths

Do **not**:

- Redefine Stages 1–4 software-proof success as already delivering practical
  fusion.
- Treat Stage-3 **600 s** offline wall (or ~0.7–1.1 s sobol clearing it) as
  realtime / control-loop qualification.
- Promote `ShadowProcessor` / `ConditionalTrajectory` as the Stage-4
  cost-qualified method (Stage 4 hosted **sobol2048** in
  `ShadowShapePreservingProcessor`).
- Use more resampling / AIS / ESS / ancestry / slot completion as the default
  next fusion cure.
- Raise budgets or drop cohort members to hide frame-8/16 refusals.
- Silently reintroduce the ~82–88 s mixture oracle as the deployable online
  method.
- Flip `confidence_qualified` / `control_qualified` from a cost or worker win
  alone.
- Substitute Matrix ToF for chronology or for Phases L/O/A.
- Move unqualified whole-history search or sobol batch work into the **5 ms**
  control loop.
- Retune locked Stage-2/3 frame-4 digests/gates after seeing new results.

---

## 9. Success definition — when fusion is practical

We can honestly say fusion is **practical for long-horizon + realtime use**
when **all** of the following hold:

1. **Phase L exited** — locked longer-horizon accuracy (at least frame-8 and
   frame-16 under predeclared gates, or a documented successor method with its
   own locked gates) with chronological discipline intact.
2. **Phase O exited** — the chosen online surface meets its declared realtime
   budget under soak/contention, without abusing the Stage-3 600 s wall, and
   without claiming 5 ms control-loop residency unless separately proven.
3. **Phase A exited** — accuracy-for-use probes for that surface pass; joint /
   shared-evidence scope is closed enough for the confidence claim being made;
   confidence/control flags remain honest (on only if their campaigns passed).
4. **Phase I exited** — controlled integration exists for the declared surface
   (shadow and/or simulated aid) with reviewable production/docs changes if any.
5. **Phase P exited** — only if physical aiding is claimed; measured contracts
   have lifted `physical_activation_deferred`.

Until then, correct language is: **Stages 1–4 foundation complete; practical
fusion not yet achieved.**

---

## 10. Needed work checklist (mapped to pathway)

### P0 — Scope and research lock

- [x] Confirm first useful surface: **shadow telemetry, authority off**
      (simulated/physical aid later).
- [x] Complete Phase R (§5); lock primary online method and sobol’s role
      (hybrid C: approximate online + sobol2048 infrequent frame-4 oracle).
- [x] Keep Stages 1–4 claims intact; open **new** stages/gates only.

### P1 — Phase L (horizon)

- [x] Predeclare frame-8 then frame-16 gates / method plan; opening = sobol2048
      capacity-refused at f8/16.
- [x] Freeze L then L' cohort reports before scoring; score under locked gates
      (`relative_navigation_phase_l_horizon_contracts`).
- [x] L' method change: `continuous_input_chronological_prefix_horizon`
      (predecessor approximate_fixed_lag rejected with diagnosis).
- [x] Frame-8 offline + online **PASS** under locked gates.
- [ ] **FAILED open item:** frame-16 **drift** online mean/CDF under locked
      gates (h0/h1). Missing-profile f16 online already clears.
      IEKS + IPLS/height-local + joint+cubature tried 2026-10-19; reverse
      Pareto; dual-seed still open → **no L'' freeze/rescore**. Next =
      component-wise chronological RTS (else escalate locked-gate blocker).

### P2 — Phase O (online)

- [ ] Declare surface-specific realtime budget.
- [ ] Incremental + whole-request + contention/soak screens; no hidden budget
      increases.
- [ ] Do not equate Stage-3 600 s pass with online readiness.

### P3 — Phase A (accuracy-for-use / confidence)

- [ ] Use-specific probes for the chosen surface.
- [ ] Full-joint or scoped shared-evidence reference before confidence /
      navigation claims.
- [ ] Keep confidence/control false until separate campaigns pass.

### P4 — Phase I (integration)

- [ ] Explicit consumer surface design; packaging; telemetry/replay.
- [ ] Any `RobotRuntime` / estimator / CLI default change updates config docs;
      hash fences intentional.

### P5 — Phase P (physical, if in scope)

- [ ] Measured timing/noise/correlation; authenticated body IMU as required.
- [ ] Keep `physical_activation_deferred` until certified.

### P6 — Explicitly do not treat as next fusion cure

- [ ] More resampling / AIS sweeps as the default next step.
- [ ] Matrix ToF as Stages 1–4 or Phases L/O substitute.
- [ ] Raising the 600 s wall to “pass” a slower oracle.
- [ ] Flipping confidence/control from a cost or worker win alone.
- [ ] Calling ConditionalTrajectory shadow the Stage-4 method.

---

## 11. Key references

### Campaign and plans

- [STATE_ESTIMATION_FUSION_CAMPAIGN.md](STATE_ESTIMATION_FUSION_CAMPAIGN.md) —
  full checkpoint history; Stage 4 PASSED; Stages 1–4 COMPLETE as **software
  foundation**; practical destination is this document
- [MATRIX_TOF_TERRAIN_FUSION_PLAN.md](MATRIX_TOF_TERRAIN_FUSION_PLAN.md) —
  deferred ToF investigation
- [OPTICAL_FLOW_INTEGRATION_CAMPAIGN.md](OPTICAL_FLOW_INTEGRATION_CAMPAIGN.md) —
  flow integration; points at fusion campaign for remaining work

### Production fences (code)

| Path | Role |
| --- | --- |
| `hexapod-server/src/control/state_fusion.cpp` | Production contact/pose fusion |
| `hexapod-server/src/sensors/flow_velocity_aid.cpp` | Flow velocity aid; physical apply deferred |
| `hexapod-server/src/control/robot_runtime.cpp` | Runtime wiring for flow/body-IMU shadow vs apply |
| `hexapod-server/src/control/cli_options.cpp` / `src/app/hexapod-server.cpp` | Launch opt-ins; shadow vs aid mutual exclusions |
| `hexapod-server/include/sensors/flow_velocity_aid.hpp` | Defaults off |
| `hexapod-server/src/control/estimator.cpp` | Uses `StateFusion` on measured paths |

### Stage 1–4 support / tests

| CTest name | Support / binary focus |
| --- | --- |
| `relative_navigation_chronological_recursion_contracts` | Stage 1 recursion / domain factorization |
| `relative_navigation_chronological_rbpf_contracts` | Stage 1 short-prefix RBPF |
| `relative_navigation_chronological_csmc_contracts` | Stage 1 CSMC rejuvenation |
| `relative_navigation_stage2_accuracy_contracts` | Stage 2 report-locked accuracy |
| `relative_navigation_stage3_cost_contracts` | Stage 3 cost + Stage-2 retention |
| `relative_navigation_stage4_worker_contracts` | Stage 4 shadow host + authority isolation |
| `relative_navigation_prediction_update_identity_contracts` | Stage-2 repair algebra (OI decomposition) |
| `relative_navigation_phase_r_research_contracts` | Phase R horizon/capacity/cost research + L gate lock handoff |
| `relative_navigation_phase_l_horizon_contracts` | Phase L hybrid-C long-horizon score on pinned cohort report |

Primary headers:

- `hexapod-server/tests/support/relative_navigation_stage2_accuracy.hpp`
- `hexapod-server/tests/support/relative_navigation_stage3_cost.hpp`
- `hexapod-server/tests/support/relative_navigation_stage4_worker.hpp`
- `hexapod-server/tests/support/relative_navigation_shadow_worker.hpp` (`ShadowProcessor`)
- `hexapod-server/tests/support/relative_navigation_shadow_shape_preserving.hpp` (`ShadowShapePreservingProcessor`)
- `hexapod-server/tests/support/relative_navigation_shape_preserving_host.hpp`
- `hexapod-server/tests/support/relative_navigation_phase_r_research.hpp`
- `hexapod-server/tests/support/relative_navigation_phase_l_horizon.hpp`

### Locked baselines (sha256 verified 2026-10-19)

| Artifact | sha256 |
| --- | --- |
| `docs/testing-baselines/hardware/fusion-filtered-prefix-report-2026-10-19-01.json` | `913c0d9d91b10f8cf66c0cd9c71a7b1951257a8db2e803bf4ab9b21d83f87540` |
| `docs/testing-baselines/hardware/fusion-branch-stage-report-2026-10-19-01.json` | `c5f1387037f7204673008d8e0a86f78b82321090f4aef13b90630ef25bdc7fbf` |
| `docs/testing-baselines/hardware/fusion-mixture-moment-report-2026-10-19-01.json` | `111f416f2d909516208631b4e0382add69af61701aa8667684c2325a8c573616` |
| `docs/testing-baselines/hardware/fusion-shape-candidate-report-2026-10-19-01.json` | `ace7feae7934fda3769e86463f29ecd45007f7e2105a8472b8ee764ba8a3d59f` |
| `docs/testing-baselines/hardware/fusion-shape-sobol-grid-2026-10-19-01.json` | `cdc7cd0564f4df0112b0242a131e1d69fe0c87a7799b7ba3767e86f661e2e11d` |
| `docs/testing-baselines/hardware/fusion-phase-l-horizon-report-2026-10-19-01.json` | `67ece5eb78a86c39d6f0e6f852593d60642f62824bed4337eb121cf38b584058` (L audit) |
| `docs/testing-baselines/hardware/fusion-phase-l-horizon-report-2026-10-19-02.json` | `cf65ab4cb7f20d84b2d9b0dc0d978d1097b408585798b8c51de13226e763057a` (L' scored) |

Rejected resampling comparison archive (retained blocker):
`docs/testing-baselines/hardware/fusion-full-law-SMC-report-2026-10-19-01.json`

### How to re-check focused contracts

From repo root (or `hexapod-server` after configuring the tests preset):

```bash
cd hexapod-server
cmake --preset tests
cmake --build --preset tests -j
ctest --preset tests -R 'relative_navigation_(chronological_|stage[234]_|prediction_update_|phase_[rl]_)' --output-on-failure
```

Phase L cohort regeneration (from `hexapod-server`, after building shape +
approximate binaries; writes a **new** report path — do not overwrite the pinned
digest without a new stage id):

```bash
python3 tools/run_relative_navigation_phase_l_horizon.py \
  --reference-dir /path/to/reference-screen \
  --shape-binary build-tests/test_relative_navigation_shape_candidate \
  --approximate-binary build-tests/test_relative_navigation_phase_l_approximate \
  --grid ../docs/testing-baselines/hardware/fusion-shape-sobol-grid-2026-10-19-01.json \
  --output-report /tmp/fusion-phase-l-horizon-report-NEW.json \
  --work-dir /tmp/phase-l-work-NEW
```


Full-repo verify remains `./scripts/verify.sh` and is broader than this fusion
slice.

---

## 12. One-line decision aid

**Correctness repair contracts pass (§13). Phase L' stays FAILED. §15 variance
family stopped at 20–22/24. §16: exact six-node **24/24**; C2 rejected; D0/D1/E
contracts/diagnostics pass; **bounded screens v1 and ieks_fault_v1 both 0/24
FAIL** (v2 worst mean 3.03, CDF 0.398; 50 ms 16/24, f16 63–68 ms). F sealed.
The user authorized continued batches under the existing gates. The
2026-10-20 review found fast-export accounting defects; see working-plan §15.
Fusion still requires accuracy and runtime qualification.**

## 13. Correctness repair after independent review — 2026-10-19

Scope: software-only, test-local; production sources, opt-ins, noise/domain
declarations and immutable reports stay unchanged. This records an authorized
implementation repair, not a new Phase-L pass or a revival of SMC as production
fusion. Do not update the pinned L' digest to hide the retained failure.

### Root causes and repair order

1. **Probability accounting first.** The old CSMC drew final paths using the
   full target probability after likelihood resampling. It also overwrote an
   unconditional systematic-resampling slot, forced reference ancestry and
   omitted the non-Markovian full-suffix ancestor weight. A one-packet exact
   target with fault probability **1/52 = 0.0192308** became **0.00337** after
   one old transition in a 100,000-draw independent-reference check. Returning
   a path in the exhaustive bank did not test its probability.
2. **Retire invalid inference, not the literature.** The batch/IPLS refinements
   treated an already conditioned posterior as the prior for the same factors,
   selected every historical noise regime using the newest fault bit, and
   preserved old mixture weights despite changed component distributions.
   Node-merged RTS snapshots omitted static camera bias and then replaced all
   component means with one mixture trajectory. These APIs now fail closed,
   without mutating branch means/covariances/weights or applying a likelihood.
3. **Damp the step, not the sensor.** Positive `ieks_measurement_lambda` now
   fails closed. Multiplying physical R is not LM. The replacement objective
   uses original independent Gaussian coordinates, the fixed original node,
   every raw packet's full-history fault identity and the original noise once.
4. **Make hosting honor its inputs.** The Sobol worker must retain actual
   predeclared plans, prediction knots and raw/missing records. No synthetic
   `nominal(i)` substitution is permitted on the worker path. The explicit
   synthetic-fixture convenience function remains for offline comparisons.
5. **Verify before rescoring.** Separate exact probability checks, exact
   linear-Gaussian trajectory checks, default-path regressions, sanitizer
   checks and real queue/thread tests from the unchanged locked accuracy score.

### Implemented mechanisms and required checks

| Area | Mechanism / test | Non-claim |
| --- | --- | --- |
| Fixed-input fault CSMC | Multinomial conditional resampling; full remaining-suffix reference-ancestor likelihood; final importance weights once; accumulated weights when resampling is off; count all surviving root ancestors | Conditional-run evidence is diagnostic, not an unbiased estimate; finite stationarity checks do not qualify fusion |
| Probability regression | Exact independent-reference tests at 1 and 3 packets, 2/4 particles, with/without resampling; every mask checked, not only returned-path membership | No new physical truth histories or general finite-budget convergence certificate |
| Original-prior joint trajectory | `relative_navigation_joint_trajectory_solver.hpp`: LM in orthogonal coordinates of original Gaussian roots, with analytic motion columns and nonlinear-input finite differences; accept only decreases in original objective; final covariance excludes LM damping | Fixed-branch nonlinear MAP/local Gauss–Newton Gaussian is NOT a posterior mean, CDF, calibrated mixture or usable control estimate |
| Exact linear check | Scalar posterior mean 1/2/covariance 1/2 (not evidence-reapplied 2/3); original chronological model vs dense oracle across six nodes, missing/overlapping exposure controls and all-good/all-fault/**mixed** histories; unchanged 1e-10 mean / 1e-11 covariance / original evidence tolerance | Synthetic algebra controls only |
| Safety / identity | Fault bits keyed by retained raw packet ID; missing packets consume no bit; unknown/excess IDs rejected; legacy refinements rejected without state mutation; cancellation returns no partial solution | No latest-fault or dominant-node shortcut |
| Worker | Input-sensitivity regression; canonical reordered receipts; duplicate idempotency; plan/epoch/source/time validation; bounded 8-record scope; cancellable quadrature; real thread/queue publication using controlled clock | No wall-time deadline or longer-horizon qualification; existing 50 ms worker freshness must not be replaced with 600 s offline timing |
| Score integrity | Non-finite per-axis scores cannot be skipped while computing a finite maximum | Existing mean/CDF/evidence gates stay fixed |

### Next implementation gate after these checks

The joint solver is deliberately a **branch-level correctness foundation**.
To become an accuracy candidate it needs an explicitly defined full-posterior
integration/mixture method, retaining all six nodes and the original fault law.
Do not score a MAP point as a posterior mean or assign Gaussian CDFs to a
nonlinear multimodal posterior. A branch mode may later prepare a
density-corrected proposal, not replace the prior or its uncertainty.

Only a correctly defined distribution can enter a new fixed-method Phase-L
comparison. Keep the old L' baseline and all unavailable slots in the score;
retain mean ≤0.25 reference SD, CDF ≤0.05 and evidence ≤0.1 nat where its
oracle is declared. Use the four frozen development histories at f8/f16 before
any new held-out/coverage campaign. No R/Q/gate retuning, old-fault freezing,
new sensor, live hardware or production authority is part of this repair.

### Verified result and retained limitation

- All **45** relative-navigation C++ targets rebuild. Final corrective suite:
  **53/53 pass** (66.41 s), including **721,966** CSMC accounting checks,
  **5,522** original-joint solver checks and **80** worker-host checks.
- The preceding broader run was **71/72**, not a green run. Its one failure
  was Phase R's capacity probe using empty records, rejected by the repaired
  admission path. The test now uses a valid, already frozen 8-frame history
  and still requires the same capacity refusal. It passes in the final suite.
  The **19** unchanged supplemental checks—including replay, asynchronous
  worker and sampling contracts—passed in that broader run. There was **no**
  second complete 72-case run; both raw logs are kept.
- ASan/UBSan/leak checks pass for the corrected CSMC, final joint solver and
  worker host. **28/28** final release/sanitized invalid CLI checks reject.
  Two actual nonlinear diagnostic replays (one converged, one withheld) match
  release/sanitized output bit-for-bit. No whole-repository verification.
- All eight default L' f8/f16 replays retain their recorded scores: **4/4 f8**
  pass; **2/4 f16** pass. h0/h1 drift remain red. No digest/gate is rewritten.
- The fixed-node-2/all-good-mask joint diagnostic completes **5/8** old
  development requests, withholds **3/8**, no retries: h1-f16 stops on
  nondecreasing objective/gradient **4.92e-8**; h2-f8/f16 reach the 24-iteration
  limit (gradients **0.0881 / 9.66**). These are fixed-branch numerical
  outcomes, **not** full-mixture accuracy/availability or a sensor diagnosis.
  No gradient tolerance, iteration budget, physical R/Q or coverage gate was
  raised to turn those outcomes into successes.
- The CSMC probability-test stream is persisted and retrospectively checked
  against **186,259** historical reservations (minimum cycle gap
  **45,574,023,824,485**, reserve 2^32). This is explicitly a **post-run** finite
  stream-separation audit, not a predeclaration or independence certificate.

[Machine-readable repair report](testing-baselines/hardware/fusion-correctness-repair-report-2026-10-19-01.json)
retains all outcomes, exact hashes, original failed run, final follow-up and
both numerical limitations. The
[source snapshot](testing-baselines/hardware/fusion-correctness-repair-source-2026-10-19-02.archive.json)
contains **112 verified files**; a fresh standalone rebuild from its extraction
passes all **5,522** joint contracts. An earlier incomplete 108-file snapshot
is retained and rejected (missing support-translation-unit headers). This is
not a complete repository/CMake rebuild package. The small evidence archive
linked by the report keeps both test logs and the pre-repair counterexample.

Production fusion / flow source digests remain the §4 values. No hardware/Pi,
default change, physical aiding, confidence/control promotion, commit or push.
An expected L' gate failure is not a failed correctness repair, and a green
contract suite does not close Phase L.

## 14. Original-joint proposal / full-posterior integration — 2026-10-19

**Predeclared experiment, before scored draws.** Production remains unchanged.
Use the corrected original-prior joint LM solver only to prepare a proposal.
For each of the six original nodes, fit the all-good history and the
deterministic fault mode fitted at original input zero (deduplicate masks).
The 24-iteration / 10-trial / 1e-8-gradient contract is unchanged. A failed
fit becomes a standard-normal proposal component, with its failure recorded;
it never removes a node, fault history or original-domain prior mass.

Take the **marginal input block of the joint covariance**, not the inverse
input precision block. Freeze an equal mixture of Gaussian and df=2 Student
components for original input zero/prior covariance and each fitted input
Gaussian. Evaluate the entire normalized proposal density at every sample.
At that input use the existing all-observation forward/reverse fault-sweep
mixture, seeded by those same deterministic masks and containing the original
fault prior. Evaluate its entire density, not the selected component density.
The weight is exactly `prior(node) phi(u) p(f) L(y|u,f) / (q(u) q(f|u))`;
motion is integrated analytically and its conditional Gaussian retained.
No local Gaussian evidence or MAP state substitutes for this weight/output.
Original domain-zero draws have zero weight, count against budget and are
not redrawn; arithmetic/identity errors withhold the whole request.

This is a bounded **offline importance-integration experiment**, not a new
online worker, resampling method, physical prior or confidence certificate.
Analytically integrating the conditional motion follows the
[Rao–Blackwellisation construction](https://arxiv.org/abs/1301.3853).

Lock **256 attempted input/fault draws per node**, all six nodes, two
separately reserved numerical repetitions for each existing h0–h3 history
at f4/f8/f16 (24 requests, no new truth histories). At most 1,536 weighted
conditional states per request; no repeated/best-run selection or budget
increase after scores. Proposal preparation is separately counted, never
posterior draws. Fresh expanded node streams must be audited and persisted
before the screen. Per-request wall limit 180 s; a timeout is unavailable
and stays in the denominator. Mean <=0.25 reference SD, truth CDF <=0.05,
evidence <=0.1 nat where an exact oracle exists remain unchanged. Reference
Monte Carlo comparisons are descriptive, not exact-oracle certification.

Required controls: marginal-vs-conditional covariance, normalized mixture
density, original-prior/constant-likelihood identity, exact short linear
motion/fault mixture, all six nodes, missing/raw IDs, failed-fit support,
domain zeros, cancellation, invalid CLI and sanitizer checks. Record all
proposal failures, ESS/max weight, mean/CDF discrepancies and elapsed cost.
If this experiment still concentrates on very few paths, reject it as the
complete solution rather than relaxing gates or growing the same budget.

### First screen result / next bounded proposal change

The declared screen completed 24/24 requests: **17/24** pass mean/CDF,
including 7/8 f4, 7/8 f8 and only **3/8 f16**. It is rejected as a complete
solution. h1-drift-f16 fails both repetitions (mean 0.386/0.368 SD, truth-CDF
0.170/0.210); ESS is 13.3/15.0 out of 1,536 attempted states. Other CDF misses
are retained, not dismissed as sampling noise or removed from the denominator.

**Next method declaration, before its draws:** a cross-node proposal-history
bank. Original-zero deterministic fault fits disagree between nodes in h1:
one node proposes a different full fault assignment. A draw from a different
assignment retains full target support but its nonlinear-input proposal is
poorly placed. This is a proposal-coverage hypothesis, not an established
sensor fault or a change to the fault prior. Pool the union of deterministic
anchor modes across all six nodes (plus all-good), validate identical raw-ID
bit order, sort/deduplicate, and prepare each node's Gaussian proposal on
every pooled assignment. Use that bank also in its forward/reverse fault
proposal. No assignment is hard-coded and no target hypothesis is removed.

Keep **256 draws/node, two repetitions, all 24 old f4/f8/f16 requests,
180 s/request and all gates**. New independently reserved numerical streams;
no best-repeat substitution. Preparation has at most seven unique histories
per node (six anchor modes plus all-good), with the same unchanged joint-solver
limits. This changes proposal coverage, not the draw budget, target or
acceptance standard. If it fails, retain both complete screens. Runtime and
confidence/control authority stay off regardless of numerical completion.

### Pooled-bank result and remaining implementation direction

Both complete screens are retained; neither is a qualification campaign:

| Fixed-budget method | f4 | f8 | f16 | Total mean/CDF pass |
| --- | --- | --- | --- | --- |
| Node-local joint proposal bank | 7/8 | 7/8 | 3/8 | **17/24** |
| Cross-node pooled proposal bank | 8/8 | 6/8 | 6/8 | **20/24** |

All 48 requests completed, all six nodes and all original fault histories
remain supported, and neither screen used a timeout retry or increased draw
budget. The second method uses distinct numerical streams, not paired common
random numbers; its better score is **not a causal proof or held-out win**.
All 24 mean scores pass for the pooled method. Its four retained CDF misses:

- h1-drift-f8-r0: **0.0623** (mean **0.0598** SD).
- h1-drift-f16-r1: **0.0579** (mean **0.0836** SD).
- h2-missing-f16-r0: **0.1028** (mean **0.1754** SD).
- h3-missing-f8-r1: **0.0501** (mean **0.1000** SD).

For h1-drift-f16, global importance ESS changes from **13.3/15.0** to
**136.9/133.7**. This is descriptive support for the coupled input/fault
proposal-coverage hypothesis, **not** independent-sample ESS, a posterior
error bound or a sensor diagnosis. The pooled method still fails the
complete screen, including a CDF miss twice the allowed 0.05; do not dismiss
that miss as noise. Successful offline requests take roughly 0.4–2.8 s,
not the worker's 50 ms freshness budget.

**Next bounded implementation:** improve integration efficiency of the
corrected distribution, not the physical model. First retain input-component,
fault-history and per-functional weight/variance contributions so missing
mode coverage can be distinguished from noisy CDF estimation. Then declare
one variance-reduced rule (e.g. fixed-count defensive-mixture stratification
with actual allocation weights, and analytically marginalised small fault
blocks) before rescoring. It must retain original-prior support, correct the
entire proposal, and keep failed/zero-domain slots in the budget. Dependency
introduced by stratification or shared points must not be presented as IID
Monte Carlo error bars. Demonstrate normalized target/mean/CDF/evidence on
short independent exact controls, then repeat the unchanged whole f8/f16
screen; no best-case/method selection is a substitute for fresh held-out
histories. Do not raise draws or relax the CDF threshold to relabel this run.

The fixed-branch solver is now connected to an actual full-target integrator;
that implementation gap is closed. The **accuracy/availability/deadline
block remains open**. No worker replacement, production default, physical
aiding, confidence/control authority, hardware test, commit or push.

### Verification and reproducibility for §14

- Final focused suite: **54/54 contracts pass**, 66.52 s. This is not the
  full repository suite, a full rebuild of every target, or Phase-L accuracy.
- New integrator: **579 checks** pass in release and ASan/UBSan/leak builds.
  **26/26** malformed CLI/stream cases reject across those two binaries.
- Three declared cases (f4, difficult f16, failing f16) replay with identical
  semantic JSON in both release and sanitized builds, excluding elapsed time.
  These six same-stream replays are reproducibility checks, not fresh draws
  or additional accuracy-screen repetitions.
- Both full experiment manifests were written before their scored draws.
  The first allocator correctly refused one overlapping reservation before
  sampling; the revised reservation-only nonce search is recorded, not based
  on observations/scores. Source/executable digests stay frozen per screen.
- Production fusion/flow hashes remain §4 values. No whole-repository verify,
  hardware activation, default change, commit or push.

The [combined report](testing-baselines/hardware/fusion-joint-proposal-report-2026-10-19-01.json)
retains all 48 requests, original source checksums, failures, numerical costs,
stream scope and the explicit reject-as-complete decisions. Its evidence
archive retains the two manifests, raw outputs, reservations, validation and
both contract logs. The final
[source package](testing-baselines/hardware/fusion-joint-proposal-source-2026-10-19-02.archive.json)
uses compiler-reported local dependencies; it is a standalone test package,
not a whole-repository build. The first source snapshot is historical only:
reconstruct its standalone test by extracting final package 02 **then**
overlaying package 01, which omits three newly used dependency headers. Do not
overwrite/relabel the first snapshot as self-contained.

## 15. Grouped diagnostics and variance-reduced integration — 2026-10-19

**Declared before the next scored draws.** Production remains unchanged.
First replay the complete existing pooled-bank screen with added diagnostics,
using its original streams only to check semantic retention. These are not
fresh trials or extra chances to pass. Report normalized mass and functional
influence by input-proposal component and complete fault history. Center
influences within their actual sampling strata; keep all descendants of one
input draw in one statistical group. No descendant-based IID error bars.

Then test one fixed method, not a parameter sweep:

1. Keep the pooled joint proposal, original Gaussian/df=2 Student components,
   physical target and all six nodes. Allocate 256 input draws per node as
   evenly as possible across every proposal component in fixed order. Use
   the **actual integer allocation fractions** in the full mixture density,
   not ideal equal weights or the density of the selected component.
2. For each input, sample the existing complete fault proposal, retain the
   complement of a canonical four-label block, and analytically sum all block
   assignments. The block depends only on persistent raw-ID order and draw
   index, not a residual, truth, sampled label or winning trajectory.
3. Correct by `q(f_complement|u) = sum_block q(full_history|u)`, evaluated from
   the **entire** normalized fault proposal. Each block assignment contributes
   `prior(node) phi(u) p(full_history) L / [q(u) q(f_complement|u)]`.
   There is **no division by the number of block assignments**. Integrate
   motion analytically as before. This is partial Rao–Blackwellisation of an
   importance estimator, not contact pruning, model/fault removal or a new
   physical Gaussian approximation.

Keep two numerical repetitions of every h0–h3 f4/f8/f16 request (24 requests),
256 input attempts/node, 180 s/request and the original mean/CDF/evidence
gates. At most 16 conditional descendants/input: **24,576 reserved states**
per request, within the unchanged 300,000-state cap. This is extra analytic
work within that cap, **not an increased independent input-draw count**;
report cost and grouped ESS, not descendant count as sample size. Domain-zero
draws are not redrawn and retain their reserved budget. No automatic retries.
Audit and persist distinct expanded streams before scoring. The old pooled
20/24 result remains retained, and the four reused truths are not held-out.

Required controls: exhaustive short-history proposal marginal normalization;
mean/CDF/evidence equality to full label enumeration; negative controls for
using selected-component density, missing allocation factors or dividing by
block size; missing/raw-ID and permutation controls; grouped-variance and
all-domain-zero budget checks; cancellation, CLI validation and sanitizers.
If the candidate fails, record every miss and retain the model/gates. A green
development screen would still require independent-reference/long-horizon,
held-out and runtime work before any confidence or production promotion.

### First variance screen and declared antithetic follow-up

The initial stratified/block-4 method completes all 24 requests and passes
**20/24** (8/8 f4, 8/8 f8, 4/8 f16). The remaining f16 misses are h0-r0
0.0772, h0-r1 0.0523, h1-r1 0.0858 and h3-r1 0.0543 truth-CDF error; all
mean checks pass. Grouped CDF integration-SE diagnostics are 0.0216–0.0308
on the failing axes. They do **not** bound error, qualify the reference or
excuse the failures. Old pooled diagnostic replays retain every scientific
field bit-for-bit in all 24 cases; these replays are not new trials.

**Before follow-up draws:** retain the exact same method, physical target,
256 input attempts/node, 24 requests, 180 s/request, 24,576 reserved-state
ceiling and gates. Add Gaussian/Student **antithetic pairs** within each input
proposal: draw `u = mean + displacement`, then its exact reflection
`2*mean-u` using the same Student scale. Allocate whole pairs evenly across
components, use the actual resulting even allocation fractions in the full
mixture density, and retain both members without outcome-dependent selection.
Fault proposals remain independent conditional on each input. Canonical block
choice still uses input index, never residual/label/truth. A statistical group
is now an input **pair** and all its block descendants (at most 32); grouped
ESS and influence diagnostics must count pairs, not 1,536 independent inputs
or 24,576 independent descendants. Whole pairs preserve each component's
original Gaussian/Student marginal and do not alter the target law.

Reserve new expanded streams before the second screen. No mixture weight,
noise, prior, bound, input count or accuracy threshold is tuned to truth.
Retain both complete screens and any new regressions. This is a different
variance-reduction construction, not a higher-budget retry or best-repeat
selection. Antithetic pairing does not guarantee improvement for every
functional; the unchanged screen must decide.

Numerical rationale: normalized deterministic-mixture weighting follows the
[multiple-importance-sampling framework](https://arxiv.org/abs/1511.03095);
original-prior defensive support follows
[Owen and Zhou](https://artowen.su.domains/reports/seis.pdf). These support the
construction, not a claim that the finite-budget accuracy gates must pass.

### Antithetic result and final bounded point-set comparison

Antithetic stratified/block-4 integration passes **22/24**: f4 8/8, f8 8/8,
f16 6/8. Retained failures: h0-drift-f16-r1 CDF **0.0678** (mean 0.0721 SD),
h1-drift-f16-r0 CDF **0.0721** (mean 0.1546 SD). No accuracy promotion.

**Declared before final comparison draws:** keep that exact proposal,
antithetic pairing, four-label sum, target and all budgets/gates. Replace the
independent per-pair uniform words with a **randomly digitally shifted Sobol
net**, independently shifted for every node/component stratum. Freeze a
64-point, 103-coordinate, 30-bit unscrambled Joe–Kuo/SciPy direction-word
table before scoring; XOR each coordinate with an audited 52-bit random
shift. Use 52-bit midpoint uniforms and the existing Box–Muller/Student
recipes. The coordinate capacity covers 34 Gaussian inputs (68 uniforms),
one Student scale, and both members' full fault-proposal draws (17 each).
Unused coordinates do not change the model or trigger redraws. Independent
random shifts preserve each point's uniform marginal, not independence
between points; all target/proposal densities remain unchanged.

Run all 24 reused development requests with fresh expanded shift streams,
256 input attempts/node, at most 24,576 descendants and 180 s/request.
Publish shift-word and deterministic-net-word counts separately. Report
weight concentration and within-stratum influence **scatter**, but withhold
within-run SE: pairs in the same net are dependent. Two numerical repeats
are not a calibrated RQMC error bound or new truth histories. Keep both
preceding complete screens; no selecting the best repeat across methods.
Validate point-table dimensions/range, deterministic row ownership, digital
shift marginal algebra, coordinate exhaustion and correlated-sample SE
withholding. If failures persist, stop this bounded family and document the
remaining integration/reference problem rather than widening a budget/gate.
The fixed allocation can use non-power-of-two prefixes of the net; those do
not retain the full Sobol balance guarantee ([SciPy warning](https://docs.scipy.org/doc/scipy/reference/generated/scipy.stats.qmc.Sobol.html)).
No convergence guarantee is inferred and the input count is not raised to
repair that property after observing scores.

### Results, retained failures and next structural step

| Complete fixed-budget screen | f4 | f8 | f16 | Total |
| --- | --- | --- | --- | --- |
| Stratified + four-label sum | 8/8 | 8/8 | 4/8 | **20/24** |
| Same + antithetic inputs | 8/8 | 8/8 | 6/8 | **22/24** |
| Same + shifted net | 8/8 | 8/8 | 5/8 | **21/24** |

All **72/72** requests complete; all mean checks pass. Neither repeated
truths nor passing f8 across three different methods constitutes a held-out
qualification. The shifted-net method retains h0-f16-r1 **0.05369**,
h1-f16-r0 **0.05875** and h1-f16-r1 **0.06061** CDF misses. Its lower worst
miss is not an overall pass or a reason to replace the 22/24 method's failures
with selected net repetitions. Every method is **rejected as the complete
solution**. The declared bounded proposal/point-set family is stopped here.

Reference-resolution audit (no new draws): reference CDF batch-SE diagnostics
on failing axes are about **0.0103–0.0129**, with reported split-Rhat near one.
Their `mixing_qualified` flag remains false. Candidate grouped-SE diagnostics
on the two antithetic misses are **0.0241 / 0.0413**; shifted-net within-run SE
is correctly withheld. These diagnostics neither establish a reference defect
nor excuse a failure. The blocked gate is distribution/integration precision,
not evidence that sensor noise, uncertainty bounds or the physical prior
should be changed.

**Next structural implementation, not another proposal tweak:** analytically
sum all six prior nodes at each input/fault-complement sample, alongside an
independent reference-resolution check. This attacks sampling error in node
mass (and gain-atom CDFs) instead of increasing independent inputs.

- Keep 1,536 total input attempts. Treat the source node/component as a
  **sampling stratum**, distinct from each of the six target nodes.
- Use the full joint mixture denominator
  `qbar(u,f_C) = sum_source alpha_source q_input_source(u) sum_block q_fault_source(f|u)`.
  Do not multiply separate marginal input/fault mixtures: their source-node
  dependence matters. Each target contribution is its original
  `pi_node phi(u) p_node(f) L_node / qbar(u,f_C)`.
- Average by **1,536 total input attempts**, not 256; exact constant-likelihood
  and six-node Gaussian controls must detect that factor-of-six error.
- At most **147,456 reserved descendants** (1,536 × 6 × 16), still under
  300,000. Report the increased analytic cost; it is not a realtime claim.
- Validate common coordinate dimension, each node's original orthogonal
  Gaussian mapping and persistent raw-ID order. Never replace one node's
  physical model with another's. A source-node domain zero is not necessarily
  a target-mixture zero: define its sampling fault proposal using its prior
  outside that source's domain, retain other valid target nodes and withhold
  arithmetic/identity errors. No prior-conditioned redraw.
- Keep input-pair grouping, original sensor/fault laws and all thresholds.
  First prove full-node/complement normalization and mean/CDF/evidence against
  independent short exhaustive/linear controls, including domain-mismatch
  negatives. Declare the numerical cohort and cost cap before any new screen.
  Audit the frozen reference precision independently; do not silently turn
  its Monte Carlo diagnostics into bounds or rewrite its frozen results.

Production, live sensors, confidence/control authority, original L' digest
and the worker's 50 ms freshness limit remain unchanged. Even a green offline
screen would not satisfy the separate runtime/held-out/physical gates.

### Verification and artifacts for §15

- Final focused suite: **54/54 contracts pass** (72.29 s), not whole-repository
  verification. New integrator: **11,103 checks** pass in release and
  ASan/UBSan/leak builds. The contracts cover exact short partial/full fault
  marginalization, actual-allocation normalization, six-node mean/CDF/evidence,
  wrong-divisor negatives, raw-ID permutation, pair identity, dependent-group
  variance/scatter accounting, net bounds and domain-zero budgets.
- **34/34** invalid CLI/stream/net-table cases reject across release and
  sanitized binaries. f4 and full-dimension f16 shifted-net cases reproduce
  identical semantic JSON in both builds, excluding elapsed time; net SE is
  withheld in every replay. These four replays are not new numerical trials.
- **24/24** old pooled diagnostic replays retain scientific fields bit-for-bit.
  Final code also retains all prior fields in **24/24** same-stream first
  variance-screen replays (excluding wall time). No old score is replaced.
- Production fusion and flow source hashes remain §4 values. No hardware,
  default/authority change, full-repository verification, commit or push.

The [combined report](testing-baselines/hardware/fusion-joint-variance-report-2026-10-19-01.json)
records all 72 scored outcomes, grouped diagnostics, reference-resolution
audit, reservations, cost and explicit reject-as-complete decisions. Full
per-history functional data are preserved in its compressed evidence archive;
the JSON index avoids duplicating those large tables. The
[source package](testing-baselines/hardware/fusion-joint-variance-source-2026-10-19-01.archive.json)
contains compiler-reported local dependencies, the frozen point table and
tooling. It is a standalone test package, not the full repository or complete
historical stream inventory. Its report records a fresh extracted rebuild.
Earlier interim source byte snapshots are not separately packaged; the final
source retains those modes and the same-stream retention checks above.

## 16. Exact six-node, measurement subspace, and blocked sampler — 2026-10-19

Working plan:
[STATE_ESTIMATION_FUSION_UNBLOCKING_PLAN.md](STATE_ESTIMATION_FUSION_UNBLOCKING_PLAN.md).
This section records what cleared as a **development screen** versus what remains
for practical fusion (long horizon + ~50 ms worker + held-out accuracy).

### Batch B — exact six-node summation (development screen cleared)

Weighting defect: rotating the summed fault block with the proposal-component
schedule made the sampling density disagree with the weight density. Independent
check confirmed it was not only a diagnostic artifact. The corrected path keeps
a **fixed** fault block across sampling groups, evaluates all six target nodes,
and treats analytic descendants as correlated.

| Screen | Result |
| --- | --- |
| Frozen 24-request reused-history gates (mean≤0.25, CDF≤0.05) | **24/24** |
| Worst CDF | **0.0369** |
| Worst mean / reference SD | **0.0925** |
| Artifact | `/var/tmp/hexapod-joint-proposal-exact-nodes-20261019-01/` |

Not claimed: held-out histories, worker 50 ms, reference perfection, production
authority, or Phase L exit. Accuracy gates stay separate from reference
uncertainty (`mixing_qualified` still false on the frozen reference).

### Batch C1 — measurement-subspace algebra (contracts cleared)

`tests/support/relative_navigation_measurement_subspace.hpp`: orthonormal
fixed-width chart of measurement rows (no singular-value rank truncation),
analytic null output covariance, exact local good/fault mixtures. Host contract
run: **95,831** checks; worst conditional log-evidence difference **~1.7×10⁻⁹**.

### Batch C2 — historical screens and subsequently repaired bridge

Method: blocked elliptical slice on `(u,z)` via existing `JointMarginalChain`
(motion block, then input + six-node categorical update), faults summed not
pruned.

**Historical diagnosis, superseded by the 2026-10-20 review:** the first screen
was attributed to reusing numerical `z` across node-specific charts. That is
not inherently an invalid target when the normalized coordinate density is used.
Screen
`/var/tmp/hexapod-joint-proposal-subspace-chain-20261019-01/`: **0/24** pass,
often single-node sticky chains; f16 wall **~22–45 s**.

**Fix:** optional `JointMarginalNode::rechart`; subspace bridge draws null `t`
once, forms physical `m=Q[z;t]`, projects into each target chart before node
weights. Contracts **430** checks. Chart-aware null draws required raising the
subspace chain RNG word limit **2²⁰→2²²** (method budget freeze, not a
mean/CDF gate change).

**Rescreen** `/var/tmp/hexapod-joint-proposal-subspace-chain-20261019-03/`:
**24/24 complete, 0/24 pass** (worst mean **5.02**, CDF **0.64**). Wall times
f4 ~2.3 s, f8 ~7–10 s, f16 ~37–67 s. **C2 rejected as a complete accuracy
method** was the historical decision; C1 algebra was retained. The later review
found that this bridge drew normals separately for every physical row rather
than sharing one null vector. That defect is repaired and independently checked;
the historical screen cannot reject the repaired implementation. The repaired
bridge was rescreened on 2026-10-21:
`/var/tmp/hexapod-joint-proposal-subspace-chain-repaired-20261021-01/`,
**24/24 complete, 0/24 pass**, worst mean/refSD **6.42**, worst CDF **0.584**.
See working-plan
[§15.5](STATE_ESTIMATION_FUSION_UNBLOCKING_PLAN.md#155-additional-c2-correctness-repair).

**Bounded-runtime implication:** seconds-scale offline chains cannot meet the
observation worker’s **50 ms** freshness contract. Online fusion requires a
separately contracted bounded estimator (Batch D), not a longer ESS budget.

### Batch D0 — sparse batch structure (contracts cleared)

`LatentTrajectory::processBlocks()` plus
`tests/support/relative_navigation_sparse_batch.hpp`: knot-blocked original-`z`
ownership, causal+FD per-exposure supports, exact local mixtures, sparse
linearization matching dense cost/gradient/Hessian. CTest
`relative_navigation_sparse_batch_contracts`: **8907** checks. f4 Hessian fill
~0.92; f8 ~0.83 (222 vs 432 prediction columns). Explicitly **not** posterior
shape, held-out accuracy, or 50 ms qualification.

### Batch D1 — bounded history (contracts cleared; accuracy/runtime open)

Frozen estimator name **`bounded_knot_summary`** before scoring:
`acquisition_interval_us=20000`, `exposure_span_us=40000`,
`admitted_freshness_us=50000` → **`lag_intervals=5`**, **`deadline_us=50000`**.
Implementation: `tests/support/relative_navigation_bounded_history.hpp` +
`tests/test_relative_navigation_bounded_history.cpp`. CTest
`relative_navigation_bounded_history_contracts`: **494** checks.

| Contract item | Result |
| --- | --- |
| Linear Schur vs sparse full-batch joint marginal (6 nodes × drift/gaps f8) | Pass; worst \|Schur−joint\| **6.8e-13** |
| Conditional (drop retired cross) ≠ marginal | Pass; worst gap **0.24** |
| Six-node prior normalization; MAP cost not a weight | Pass |
| 1-D mixture mode≠mean (Gaussian boundary not mixture) | Pass; gap **1.37** |
| 50 ms miss withholds fresh; epoch/identity does not reset | Pass (policy) |
| Development mean/CDF screen (0.25 / 0.05) | **Not run / not claimed** (`development_screen_passed=false`) |
| Wall-clock ≤50 ms | **Not claimed** (`deadline_wall_clock_achieved=false`) |
| Production / confidence / control authority | Unchanged; flags stay false |

### Status vs practical fusion

| Claim | Status |
| --- | --- |
| Exact-node offline development screen | Pass (reused histories only) |
| Measurement-subspace algebra | Pass (contracts) |
| Subspace blocked sampler development screen | **Fail** (repaired rescreen 2026-10-21, 0/24; worst mean 6.42, CDF 0.584) |
| Sparse batch structure (D0) | Pass (contracts only) |
| Bounded history (D1) contracts | Pass (structure/policy only) |
| Bounded history development screen (v1) | **Fail 0/24** (mean 3.29, CDF 0.418) |
| Bounded history development screen (ieks_fault_v1) | **Fail 0/24** (mean 3.03, CDF 0.398) |
| Bounded history wall-clock ≤50 ms | **Fail** (16/24; f16 63–68 ms after cost cut) |
| Observability E0 (measurement rank) | Pass (diagnostic contracts only) |
| Observability E1 (output-scoped utility) | Pass (diagnostic report only) |
| Held-out F | **Sealed** (`held_out_opened=false`) |
| Phase L / L'' | Unchanged failure / no new digest |
| 50 ms worker / production / confidence/control | Unchanged; not promoted |

### Batch E0 — measurement rank (diagnostic contracts)

Frozen name **`measurement_rank_audit_v1`**. Rank tol **1e-8·max\|λ\|**. Five
motions f4: measurement rank **8**/30, prior-dominated **~0.73**, command-only
rank **0**.

### Batch E1 — output-scoped utility (diagnostic report)

Frozen name **`output_scoped_observability_v1`** before scoring. Same test binary
`relative_navigation_observability_contracts` now covers E0+E1 (**751** checks).
Report: `docs/testing-baselines/hardware/fusion-observability-utility-report-2026-10-19-01.json`.

| Item | Result |
| --- | --- |
| Flow-only VH prior-dominated / constrained (5 regimes × 3) | **4** / **11** |
| Worst cross-group \|cov\| (flow-only) | **3.01e-5** |
| Worst cross / VH-internal (flow-only) | **1.16** |
| Independent-range diagnostic: height constrained regimes | **5**/5 |
| Attitude/gyro diagnostic constrained fields | **25** |
| Contacts/command-only measurement rank | **0** |
| Height certifies yaw / truth leak / stationary pseudo-meas | All false |
| Authority / development screen / 50 ms / fusion unblocked | All false |

### Batch F0 — held-out freeze stub (not opened)

`docs/testing-baselines/hardware/fusion-held-out-freeze-2026-10-19-01.json`:
**`held_out_opened=false`**. Gates 0.25 / 0.05 / 50 ms retained.

### D1 development screens — FAIL (2026-10-19)

Gates **mean ≤0.25**, **CDF ≤0.05**, **50 ms** never retuned. Held-out sealed.

**v1** `bounded_knot_summary`: 0/24; worst mean **3.290**, CDF **0.418**;
f16 **158–195 ms**. Report:
`fusion-bounded-knot-summary-screen-20261019-01.json`.

**v2** `bounded_knot_summary_ieks_fault_v1` (frozen before score:
`fusion-bounded-knot-summary-ieks-fault-v1-freeze-20261019-01.json`):
iterated MAP (≤4, solve-only ridge), causal supports, six-node×{good,fault}
components, one-sided physical FD, node-parallel. Rescreen **0/24**.

| Horizon | max seconds | ≤50 ms | notes |
| --- | --- | --- | --- |
| f4 | **3.6 ms** | 8/8 | best mean **0.103**, CDF **0.0515** (CDF miss) |
| f8 | **12.6 ms** | 8/8 | |
| f16 | **68.3 ms** | 0/8 | ~2.5× vs v1; still over budget |
| **Overall** | | **16/24** | passes **0/24**; worst mean **3.032**, CDF **0.398** |

Artifacts: `/var/tmp/hexapod-bounded-knot-summary-ieks-fault-v1-screen-20261019-01/`,
`fusion-bounded-knot-summary-ieks-fault-v1-screen-20261019-01.json`.

### Superseded decision point — reviewed 2026-10-20

Bounded online exports in this family remain far from the frozen development
gates that exact six-node offline already clears on the same histories.
The subsequent user instruction authorizes further software batches. Keep the
existing gates and held-out seal. Review found omitted retired-innovation output
terms and invalid peak-likelihood node weighting in these fast exports; those
need correction before treating their scores as a method-class verdict.

**Options (pick one):**
- **A.** Keep 0.25/0.05/50 ms; authorize a new method class (lag-local fault
  enumeration, or non-50ms SLA for exact-node worker path).
- **B.** Explicitly redefine approximate-online product gates (predeclare +
  document; do not silently loosen).
- **C.** Defer online fusion until observability/excitation or physical aiding
  changes information content (E utility report).

**Next:** Continue under the unchanged gates using the
[fast-export review and next experiment](STATE_ESTIMATION_FUSION_UNBLOCKING_PLAN.md#15-correct-the-fast-export-accounting-before-selecting-a-new-method).
The alternatives above remain product choices, not a requirement to pause
authorized implementation work.
