# Locomotion progress and actuator-capacity campaign

Started: 2026-09-23
Starting baseline: `24cf1c0`; the visualiser and command-channel work is included in this checkpoint.
Plant: built-in hexapod, 0.14 m body command, Pinocchio proximal solver mode 1.
Scope: more useful forward/reverse/strafe progress at a given input without losing the recently recovered support and swing clearance. Keep the existing architecture and safety limits.

Roadmap §5 observation map (accounting categories → existing fields/traces,
defaults off): [STRIDE_CAPACITY_OBSERVATION.md](STRIDE_CAPACITY_OBSERVATION.md)
(`scripts/list_stride_capacity_observation.py`). Completed-stride table from
opt-in `HEXAPOD_WALK_CAPACITY_TRACE`: `scripts/analyze_completed_strides.py`.

This campaign follows [the support and clearance repair](SEQUENTIAL_WALK_DISTANCE_LEFTOVERS.md#326-planted-foot-reach-and-measured-contact-swing-clearance-2026-09-22). Its benchmark is the **measured body motion**, not the requested step length. It also follows the developing [visualiser command channel](VISUALISER_COMMAND_CHANNEL.md); existing visualiser changes belong to their author and are preserved.

## First evidence and interpretation

One rebuilt, isolated `forward_walk` run at the normal motor setting gave:

| Signal | Value | Interpretation |
|---|---:|---|
| Requested / mean governed / mean actual forward speed | 0.200 / 0.162 / 0.0885 m/s | Body collected about 55% of governed speed in this run. |
| Mean gait step length / frequency | 42.3 mm / 0.802 Hz | A larger requested step does not establish a larger planted stroke. |
| Mean planted stroke used, legs 0–5 | 30.6, 35.7, 31.0, 30.4, 40.1, 37.5 mm | The stroke latch allowed about 97–100 mm, but substantially less was used while loaded. This is a per-sample mean, not a completed-stride displacement. |
| Loaded-stance workspace limiting, legs 0–5 | 0%, 0%, 80.7%, 80.4%, 92.1%, 95.7% | The middle/rear four legs frequently reach the current geometric boundary. Confirm direction and remaining reach before shifting nominal foot positions. |
| Raw contact during planned swing, legs 0–5 | 21.7%, 9.9%, 52.3%, 48.2%, 27.5%, 30.1% | In particular, the middle pair often remains in contact during scheduled swing. The phase census below locates this mostly near liftoff and touchdown, not at apex. |
| Peak servo torque / stall torque | 54.6% | One peak over 18 joints and a whole run. It is **not** available torque reserve: assisting torque falls with measured joint speed, and the metric does not report requested-versus-available saturation. |
| Maximum commanded joint rate | 7.480 rad/s | The target rate touches its no-load cap. This does not say that an actual joint reached that speed. |
| Solver held samples | 0 | This run passed its named gate. |

A second isolated run with *only* simulator stall torque multiplied by `0.73` passed: actual forward speed 0.0883 m/s, net horizontal distance 1.067 m versus 1.073 m normally, and zero held samples. Its peak fraction of the **reduced** stall torque was 72.6%. This single pair suggests stall torque is not the main forward-progress constraint at this command. It does not establish a safe hardware reserve or a result for turns, transitions, or higher speed. The same 7.480 rad/s no-load speed remained in both runs.

The simulator currently uses 1.471 N·m and 7.480 rad/s for its nominal MG996R. [TowerPro's MG996R page](https://towerpro.com.tw/product/mg996R/) lists 11 kg·cm (about 1.079 N·m) and 0.15 s/60° (about 6.98 rad/s) at 6 V. The nominal simulator stall torque is about 36% above that listing. Servo variant, supply voltage, gearing, and actual hardware still need identification; this comparison is not authority to change the plant constants during a gait experiment.

The machine-readable baseline, binary hashes, all six per-leg rates, and both process outcomes are in [locomotion-capacity-baseline-20260923.json](contact-snapshots/locomotion-capacity-baseline-20260923.json). These are two isolated observations, not a repeatability campaign.

## Batch A1 — directional reach and swing phase (2026-09-23)

The rebuilt live test now reports four equal swing-phase bins, raw and fused contact per bin, FK foot height relative to the previous stance contact, and fixed-height directional reach along the commanded stance stroke. An opt-in `HEXAPOD_WALK_CAPACITY_TRACE=1` emits one JSON record per leg and control sample with phase, contacts, foot pose, reach, and joint target/measured angle and measured rate. This is test instrumentation; the production gait and physics defaults are unchanged. The reach query tests the femur–tibia annulus only, not servo angle limits, ground clearance, or achievable force.

Three isolated forward repeats, plus reverse and turn controls, passed their existing named gates with zero held samples. The [census JSON](contact-snapshots/locomotion-capacity-census-20260923.json) records the binary hashes, all six legs, and every phase bin.

| Loaded stance (forward) | R3/L3 (body +X pair) | R2/L2 (middle) | R1/L1 (body −X pair) |
|---|---:|---:|---:|
| Mean remaining geometric travel in stroke direction | 192–204 mm | 9.2–9.9 mm | 0.10–0.14 mm |
| At stance entry | ≥250 mm probe cap | 67–69 mm | 0 mm |
| At the same XY but a hypothetical −0.14 m body-frame foot height, on valid geometric samples | roughly 175 mm | roughly 35–37 mm | roughly 41–43 mm |
| Mean *commanded* loaded-stance foot z | roughly −0.128 m | roughly −0.146 m | roughly −0.158 m |

Reverse mirrors the reach split: R3/L3 fall to roughly 0.1 mm; R1/L1 gain roughly 193–204 mm. This supports a directional workspace bottleneck, not a single bad leg or a frame-swap diagnosis. The hypothetical-height row excludes samples that are already outside the annulus at that counterfactual height; it isolates geometric sensitivity, not a realizable gait. It is **not** a proposal to lower the robot or bypass height hold. The rear pair's commanded foot height and XY together place it at the annulus boundary when forward stance begins. The body-pitch mean was roughly +0.054 rad, but this census cannot apportion the height difference among forward lean, measured-tilt feedback, sag compensation, and terrain bias.

Across the three forward repeats, raw contact in the R2/L2 planned swing was:

| Swing phase | R2 | L2 |
|---|---:|---:|
| 0–25% | 86.8% | 94.7% |
| 25–50% | 38.6% | 23.4% |
| 50–75% | 1.4% | 0% |
| 75–100% | 83.2% | 74.8% |

The middle pair does clear contact around the central swing, so “dragging for half the swing” would be misleading. It tends to leave late and contact again early. The FK-height trace is not the 18 mm contact sphere's bottom clearance, so do not turn these percentages into a clearance claim without the sphere/manifold trace.

Two single-variable screens were run and **reverted**: an inward neutral reach fraction of 0.50/0.45 raised isolated forward speed only about 2–4% and did not preserve useful rear reach after touchdown; reducing forward lean to 0.75/0.50 reduced speed from about 0.088 to 0.086/0.083 m/s. They did not reach the campaign's ≥10% selection target; no repeatability or wider safety qualification was claimed. Neither setting remains available in production.

Next geometric diagnostic: record the committed swing foothold before/after body rotation and reach projection, alongside the effective body-height/lean components. This will distinguish a foothold planted at the wrong XY from one constrained as the loaded Z target extends. Any placement screen must include the resulting support polygon and stance-foot slip.

## Batch A2 — actual motor envelope (2026-09-23)

The simulator now has an opt-in accepted-first-attempt trace of all 18 joints: error, measured joint speed, requested torque, speed-dependent available torque, applied torque, load-bearing classification, and timestep. The [motor-capacity report](contact-snapshots/locomotion-motor-capacity-20260923.json) is from one isolated forward case on the unchanged production motor model. Its analyzer checks the torque-speed formula, saturation clamp, and peak actuator impulse against `applied torque × dt`; the existing servo PD and torque-saturation unit tests pass.

Across 7,180 healthy substeps (129,240 joint samples), the trace found **zero torque-envelope clipping** and no zero-available-torque samples. The largest per-joint 99th-percentile `|requested| / available` was 0.537 (L2 coxa while load-bearing); the highest 95th-percentile actual joint speed was about 5.9 rad/s (R2 tibia while not load-bearing) versus the 7.48 rad/s model no-load speed. Twenty `RecoveredRetry` substeps, about 0.3% of the walk window, were excluded because their actuator equation differs from a healthy first attempt. The analyzer's worst torque-envelope, clamp, and torque-times-timestep impulse discrepancies were below 1e-10 in their respective units. This is strong evidence that the *simulated* servo torque limit is not what truncates ordinary forward strokes. It does not establish hardware current, temperature, voltage, or safe acceleration headroom, and it does not clear the skipped retry moments.

The controller target-rate maximum can still touch 7.48 rad/s while measured joint rates and torque requests remain well inside their operating envelopes. Target-rate saturation and motor-torque saturation must remain separate metrics. The next lever remains the touchdown XY/loaded-Z reach coupling; do not raise motor torque or cadence on this evidence.

## Batch A3 — where the foothold is lost (2026-09-23)

An opt-in `HEXAPOD_FOOTHOLD_REACH_TRACE=1` now emits each leg's current swing endpoint, target before reach projection, emitted target, pose/height terms, and contact/phase. [The analyzer](../scripts/analyze_foothold_reach.py) pairs consecutive samples at stance–swing boundaries. This is observation only when the flag is absent. The [boundary report](contact-snapshots/locomotion-foothold-boundary-20260923.json) records the paired screen and binary hashes.

The limiting rear R1/L1 pair in forward travel has a **56.8/57.8 mm mean one-tick target jump at liftoff**. The swing Bezier starts at `anchor + ideal stance velocity × duty/frequency`, but the preceding planted target was already projected onto its reach boundary. The ideal start is not the actual end of stance. At late swing, the mean planned endpoint has body X near −0.20 m; pose rotation and reach projection leave the emitted foot near −0.16 m. At the first stance sample it is near −0.148 m with body-frame Z near −0.158 m and another 12–13 mm XY projection. Thus extending the planned endpoint does not automatically buy the planted pair more stroke. Mean commanded pose pitch was about +0.198 rad while measured pitch was about +0.056 rad in this trace; these are different quantities, and the trace does not establish that pitch alone causes the loss.

One test-only screen latched the **last emitted reachable stance XY** as swing's starting XY. On the same binaries, the rear-pair liftoff jump fell to 7.4/7.4 mm. Isolated forward body speed rose 0.0886→0.0952 m/s and reverse magnitude 0.0891→0.0948 m/s, with zero held steps. But the forward limiting-pair planned-swing contact increased from 27/31% to 40/42%; reverse shows the mirrored front-pair increase from 27/29% to 40/42%. That trades trajectory continuity for more foot dragging, and the single-run 7.4/6.5% progress increases fall below the campaign's ≥10% selection target. The screen was **fully reverted**; there is no production gait change.

The next bounded candidate was to couple actual-start geometry to earlier physical liftoff. Batch A4 tested and rejected that simple coupling. The next experiment must reference **post-projection world contact height** during liftoff, not just reshape the nominal-height arc.

After removing the screen, the rebuilt default-off tree passed `foot_reachability`, `body_controller_height_hold`, `body_controller_velocity`, and the complete sequential `physics_sim_walk_distance` CTests (4/4). This verifies the new observation path did not change the default walking result. The longer visualiser and gait campaigns below remain open.

## Batch A4 — smooth earlier lift did not restore physical clearance (2026-09-23)

A second test-only candidate combined the actual reachable stance XY as swing start with a C1 vertical arc proportional to 16(t(1−t))² instead of 64(t(1−t))³. It retained the same zero-slope endpoints, apex height, and swing duration. On a same-bin single-run comparison, forward body speed rose 0.0887→0.1016 m/s and reverse magnitude 0.0891→0.1008 m/s, with zero held samples. These are promising *single observations*, not five-run medians. The [screen report](contact-snapshots/locomotion-swing-boundary-lift-screen-20260923.json) records them.

The physical result failed two more important checks. In forward travel, the rear R1/L1 feet were in raw contact through roughly **79% of the first swing quarter**, up from 21/30% on the default. Their mean measured lift relative to the previous stance contact fell from about +2.6 mm to slightly below zero. The earlier nominal arc did not help because the **emitted** early-swing body-Z target moved about 23 mm *down*, from roughly −0.136 m to −0.159 m. The former unreachable swing-start XY had been projected upward by the reach clamp, giving accidental immediate clearance; anchoring the swing at reachable XY removed that upward projection. A smooth profile referenced to the unloaded nominal anchor is therefore not equivalent to a clearance trajectory referenced to the last real contact. The middle pair did unload more cleanly, but this cannot excuse the limiting pair's extra drag.

The global candidate also made isolated turn-in-place rotate **against** the +0.45 rad/s command (yaw −3.03 rad versus +2.80 rad default). The command census retained the positive yaw command and the solver held zero samples, so this is a gait/contact outcome, not a command-sign or bus fault. It fails the unchanged turn gate and was fully reverted. A separate trace found zero early-contact samples forced to touchdown phase on either plant; the contact-response phase rule is not this early-liftoff cause. Do not change that rule on this evidence.

Next: compute a smooth liftoff clearance floor from the *last measured contact-sphere height*, after body-pose transform and reach projection, while preserving feasible XY and zero endpoint discontinuity. Measure sphere clearance, early joint tracking and available torque at that point, and the contact force of the remaining supports. Test forward/reverse and turn independently before any production proposal. Restricting the candidate to linear commands could avoid the turn failure, but would introduce a command-transition boundary; it requires its own transition regression rather than being treated as a free gate pass. To repeat the first-quarter target/measured census on the production settings, run one isolated walk-distance case with HEXAPOD_WALK_CAPACITY_TRACE=1 and pipe combined output to scripts/analyze_swing_liftoff.py.

After removal, the rebuilt default-off tree passed foothold_planner, foot_reachability, contact_foot_response, and the full sequential physics_sim_walk_distance CTests (4/4). No failed candidate behavior remains enabled.

## Batch A5 — contact-referenced clearance after reach projection (2026-09-23)

An opt-in screen, `HEXAPOD_SWING_CONTACT_CLEARANCE_SCREEN=1`, raises a swinging foot toward its last support-foot world height plus the existing swing lift, **after** the normal reach projection. It smooths the correction to zero at liftoff and touchdown, reprojects the result into the same reachable annulus, and leaves the default path unchanged. The reference is the measured-pose FK foot-tip centre retained at support, not a direct manifold measurement of the 18 mm contact sphere's bottom. This distinction matters when interpreting clearance.

The first global screen improved isolated forward/reverse progress but reversed turn-in-place yaw. The retained experiment therefore runs only for pure planar translation with exactly zero commanded yaw. This is a diagnostic restriction, **not** a production-ready mode boundary: turning or mixed commands can cross it mid-swing.

Five matched isolated runs per translation direction, on the same binaries, passed their named gates with zero held samples:

| Metric | Screen off | Screen on |
|---|---:|---:|
| Forward median body speed | 0.08928 m/s | 0.09958 m/s (+11.5%) |
| Reverse median body-speed magnitude | 0.08724 m/s | 0.09891 m/s (+13.4%) |
| Planned-swing raw-contact fraction, forward | about 30.6–31.6% | about 20.8–21.6% |
| Planned-swing raw-contact fraction, reverse | about 30.4–31.7% | about 21.1–21.7% |
| Minimum body height, forward | 0.1425–0.1442 m | 0.1392–0.1411 m |
| Minimum body height, reverse | 0.1426–0.1441 m | 0.1382–0.1406 m |

The complete sequential walk-distance test passed once with the translation-only screen, including turn-in-place. A separate opt-in run passed 12/12 selected tests: v16 exact replay at 200/120/240/480 Hz, walk entry, walk stability, oblique clearance, slow-forward and WAVE clearance, slow-forward contact loss, static tripod, and the canonical locomotion regression suite. The 60-second stand gate passed. Single paired full-profile strafe-left and strafe-right cases passed with zero held samples; net displacement was 0.132→0.148 m and 0.130→0.159 m, respectively. These are **one pair each**, not strafe repeatability evidence.

The opt-in **fails** the unchanged `locomotion_regression_suite_stress` gate. Its `long_walk_observability` scenario expects an eventual TIP_OVER or BODY_COLLAPSE within the 60-second stress window. Screen off passed with TIP_OVER at step 4236, path 1.587 m; screen on ran all 12,000 samples with no fault, path 3.814 m. Both runs had zero held physics samples. The separate 25-second `long_walk_contact_health` case passed with the screen on, no fault or held sample, and path 1.196 m. An absence of a fault is not a safety failure by itself, but it violates the observability test's deliberately fault-positive contract. Do not relabel it green or weaken the gate on this evidence. The screen remains **opt-in only**, and no production gait/default change is selected.

The [A5 machine-readable report](contact-snapshots/locomotion-contact-clearance-screen-20260923.json) records the paired outcomes and binary hashes. Before reconsidering this candidate, resolve the mixed-command transition boundary, measure actual sphere-bottom clearance and support forces (not FK alone), repeat strafe/diagonal and long-run comparisons, and decide separately how to verify safety detection without requiring a healthy candidate to topple on one particular stress trajectory. The last point is a test-contract decision, not permission to loosen the existing gate.

## Batch A6 — physical sphere/load audit and yaw boundary (2026-09-23)

The simulator now offers an opt-in `HEXAPOD_FOOT_PHYSICS_TRACE=1` record at each bus response. It reads each tibia's **actual compound collision sphere** centre and radius, computes signed clearance to the built-in ground plane, and reports the proximal normal impulse summed over that command's physics substeps. The analyzer pairs this with the controller's opt-in phase trace by stream order; 14,394 of 14,400 leg samples paired in each isolated forward run. A positive normal impulse can coexist with no *final* manifold contact because the impulse is accumulated during substeps and contact is sampled after the step. No wire field or default behavior changed.

One paired forward run confirmed real unloading, rather than only a commanded FK change:

| Physical signal during planned swing | Screen off | Screen on |
|---|---:|---:|
| R2 early contact / late contact | 79% / 89% | 56% / 55% |
| L2 early contact / late contact | 90% / 72% | 65% / 53% |
| R2 mid-swing mean sphere-to-plane clearance | 9.0 mm | 14.4 mm |
| L2 mid-swing mean sphere-to-plane clearance | 13.5 mm | 14.4 mm |
| L2 early mean normal impulse per bus command | 0.027 N·s | 0.0087 N·s |

The middle pair is **not fully unloaded** near liftoff/touchdown. R2 early mean impulse actually rose slightly despite fewer contact frames, so neither contact fraction nor mean impulse alone is a complete support metric. This is a single matched physical trace, not a five-run force census.

An explicit-only translation → mixed yaw → pure turn → translation probe then exposed a target discontinuity in the A5 exact-zero-yaw screen: a mid-swing foot target jumped 13.1 mm when yaw became 0.04 rad/s, versus 5.8 mm with the screen off. The opt-in screen now multiplies its correction by `1 − smoothstep(|yaw| / 0.20)`. In one repeated probe the boundary jump fell to 3.1 mm, near the 3.0 mm p95 ordinary per-tick target change; the full sequential walk-distance and canonical locomotion suites passed with this blend. Pure turn receives no correction because planar translation is zero. The new probe is explicit-only and does not silently add a new default CTest gate.

The fault-positive long-walk stress test still fails with the blended screen: 12,000 samples, path 3.525 m, no fault, zero held; default-off still passes its expected TIP_OVER test. In contrast, the existing explicit safety cases `tilt_safety_trip` and `tilt_safety_immediate` both passed with the screen on and reported TIP_OVER with zero held. That is evidence that detection still functions for those unsafe commands, **not** authorization to remove the unchanged long-walk expectation. Production remains screen-off. The [A6 measurement report](contact-snapshots/locomotion-physical-clearance-yaw-20260923.json) records the limited screen and checks.

Next qualification: repeat the physical sphere/load trace across seeds and directions; test mixed yaw over full strides; check the solver's 240 Hz p99 and ten-minute feasible-gait soak. The A7 isolated diagonal sweep and separate safety probe below are partial steps, not substitutes for those campaigns. Do not silently reinterpret the current stress failure or change the 0.45 rad/s rate/path policy.

## Batch A7 — directional qualification and long-walk safety split (2026-09-23)

Five matched opt-in-off/on pairs were run for each of forward, reverse, left/right strafe, and left/right diagonal travel on the same rebuilt physics binary. All **60 isolated named gates passed with zero held samples**. Median forward body speed rose 0.0891→0.0994 m/s (+11.5%); reverse magnitude rose 0.0878→0.0994 m/s (+13.2%). Median net displacement improved +18.9%/+20.0% for left/right strafe and +14.0%/+21.1% for left/right diagonal travel. Forward/reverse planned-swing raw-contact fraction fell from about 31–32% to 21%. The screen's worst minimum body height was lower by roughly 3–4 mm in these short walks but remained within their named gates. The strafe/diagonal cases do not expose an equivalent contact-sphere penetration metric; their zero-valued field must not be interpreted as zero penetration.

The long-walk blocker is more complicated than the earlier single-run “healthy walk fails a fault-positive gate” observation. Three repeated 60 s runs **per mode** under identical long-walk configuration produced: screen off, one no-fault completion and two `BUS_TIMEOUT` after physics holds; screen on, one no-fault completion, one `BUS_TIMEOUT` after holds, and one `TIP_OVER` that nominally passed the old gate but also recorded a failed physics read and ten held steps. Captured first failed solver reasons for the timeout runs were `SpeedLimit`. The old stress case therefore cannot establish healthy long-run robustness for either mode from one pass or one no-fault completion. The sample is small and not a controlled distribution estimate. No stress limit or fault expectation was changed.

An explicit-only `long_walk_injected_tilt_safety` probe now uses the same long-walk controller settings but presents one 0.90 rad measured-roll sample after 13.5 s. It requires `TIP_OVER` on that exact sample, with no failed read or held physics sample. Both off and on passed at step 2700. This verifies safety detection under the relevant configuration without requiring the physical plant to fall; it does not verify the plant's response to a physical push. A direct physical-pose injection was attempted but caused extreme penetration/held state, so it was reverted. The probe has its own CTest and is excluded from the canonical/stress profiles so it is not accidentally run twice; it does not replace the current stress gate.

**Decision:** screen stays opt-in. Before longer promotion campaigns, classify the shared long-walk SpeedLimit/hold failures separately from the candidate's clearance effect. A future test-contract split should require a *healthy* full-duration walk (zero held/read failures, existing motion/clearance gates) plus this explicit safety challenge; never count a BUS_TIMEOUT or a held-sample-associated `TIP_OVER` as safety success. The [A7 machine-readable report](contact-snapshots/locomotion-clearance-qualification-20260923.json) records the paired scorecard and the limited stress sample. Use `TMPDIR=/var/tmp` for subsequent WSL runs: earlier replay bundles filled the 3.9 GB `/tmp` tmpfs. Those bundles were moved intact to `/var/tmp/hexapod_locomotion_regression_archive_20260923` with a symlink retaining the old path; no bundles were deleted, and `/tmp` has free space again.

One further off/on long-walk pair with `TMPDIR=/var/tmp` completed the full 60 s with no fault or held sample in either mode; both still failed the existing fault-positive expectation. This rules out “every long walk fails physically,” but does not prove that the earlier intermittent holds were caused by the full temporary filesystem. Do not attribute causality without a controlled repetition.

## Batch A8 — honest 60-second health gate and first hold classification (2026-09-23)

The former `long_walk_observability` gate was fault-positive: it failed healthy no-fault completions and could pass a `TIP_OVER` that followed a failed physics read. Its requested motion also contained a sudden **0.6 m/s sideways tripod command**, originally intended to provoke instability. Keeping that input while demanding 60 s of healthy walking was not a sound qualification test: in an initial three-pair attempt under the corrected no-fault rule, production default passed 3/3 but the clearance screen passed 2/3, with one genuine no-hold `TIP_OVER`. In eight further production-default runs of the old input, four completed and four tipped without any held sample. Those are physical stress outcomes, not evidence that the health gate should ignore tilt.

The scored stress-profile case now uses [a separate 60-second feasible mixed-gait scenario](../hexapod-server/scenarios/05_long_walk_feasible_health.toml). It preserves the same phase durations, body height, gaits, directions and yaw requests, changing only the deliberately destabilising sideways speed from 0.6 to **0.10 m/s**. The evaluator requires *every* requested WALK sample (10,800 at the current 5 ms bus cadence), a return to STAND, zero faults, zero held solver samples, zero failed reads, and the existing path, stride, transition, stance-anchor, tracking and foot-height limits. The obsolete fault-time keys were removed from the manifest; none of the remaining numerical acceptance limits or plant/safety settings changed. The original scenario remains unchanged as explicit-only `--case long_walk_aggressive_diagnostic`. It is not silently dropped or counted as a healthy-walk pass.

Five matched default-off/on pairs on the new health scenario passed **10/10**: 60 s, 10,800 walking samples, 31 strides, no fault/read failure/hold. Median path was 2.896 m off and 3.022 m on; the worst reported contact penetration was 1.38 mm off and 1.44 mm on. The independent exact-sample measured-tilt CTest passed in both modes after the scenario split. These runs qualify the *test split*, not production promotion: there is no 100-seed, ten-minute soak or 240 Hz p99 result for this candidate.

The first captured hold on the original aggressive input was **not** a five-foot hyperstatic contact: two unique contacts (IDs 7 and 19, joints 7 and 19), no duplicates, with a swing femur as the speed-limit frame. At dt 1.667 ms the first attempt reached link ω 10.47 rad/s, the retry 10.85 rad/s, against the unchanged 10 rad/s guard; peak joint target error was 1.49 rad. The first attempt's 6 ADMM iterations and zero NCP dual residual do not indicate solver exhaustion. A trace-only addition now prints the winning leg's joint angles, rates, targets and errors if the next hold occurs. Eight subsequent runs on that same aggressive input produced four clean completions and four no-hold physical tilts, so no second held sample was captured with the expanded trace. Do not infer a specific leg or prescribe a torque/solver change from this record. The [A8 report](contact-snapshots/locomotion-long-walk-health-split-20260923.json) records the binary hashes and bounded outcomes.

**Decision:** keep the clearance screen opt-in. The new healthy long-walk gate and the separate safety challenge are ready for routine verification; the original aggressive input remains diagnostic. The swing-femur SpeedLimit hold is a distinct intermittent issue and the tilt behaviour of the aggressive input is a separate physical-stability question. Neither is resolved by this test-contract repair.

Reproduce from the repository root, using the already-built live simulator:

```bash
source scripts/lib/pinocchio_env.sh
export TMPDIR=/var/tmp
export HEXAPOD_PHYSICS_SIM_EXE="$PWD/hexapod-physics-sim/build/hexapod-physics-sim"
unset HEXAPOD_WALK_TEST_SOLVER_MODE
ctest --test-dir hexapod-server/build-tests \
  -R '^locomotion_regression_suite_(stress|long_walk_tilt_safety)$' --output-on-failure
HEXAPOD_SWING_CONTACT_CLEARANCE_SCREEN=1 ctest --test-dir hexapod-server/build-tests \
  -R '^locomotion_regression_suite_(stress|long_walk_tilt_safety)$' --output-on-failure
hexapod-server/build-tests/test_locomotion_regression_suite \
  --case long_walk_aggressive_diagnostic --emit-metrics-json
```

## Batch A9 — live seeded rare-failure qualification (2026-09-23)

The live regression binary now accepts `--perturbation-seed N`. It uses the
existing exact-replay seed channels at scale 0.25 to perturb the initial body
pose by at most 0.75 mm horizontally, 0.375 mm vertically, 0.1875° in roll or
pitch, and 0.25° in yaw, and seeds simulator contact ordering in the child
process. This exercises *live controller output*; it does not change the frozen
v16 command fixture. The two-process live run remains timing-sensitive: the
same seed on the historical aggressive input produced healthy completion, a
no-hold `TIP_OVER`, and a `SpeedLimit` hold across repetitions.

On identical test and simulator binaries, seeds **0–99** each ran the feasible
60-second mixed walk with the clearance screen off and on. **200/200** runs
completed all 10,800 requested WALK samples and returned to STAND: zero
faults, failed reads, or held solver samples in either mode. Maximum reported
contact penetration was 1.69 mm off and 1.49 mm on; maximum roll was 0.112 and
0.130 rad. The scored mixed-route path median was 2.894 m off and 3.036 m on;
the screened path was longer in all 100 pairs, with mean on/off ratio 1.050.
Because the main sequence always ran off first, five further seeds were run
in **on-then-off** order. All ten runs passed and the screened path remained
longer in all five pairs. Path length is total travel around the mixed route,
not proof of a 10% useful-direction capacity gain.

A traced repeat of the old 0.6 m/s sideways input gives a separate causal
sequence. Body roll crossed 0.3 rad at step 3197. R2 entered planned stance
without raw foot contact at step 3217, and the roll crossed 0.5 rad at 3227;
that planned-support/contact mismatch lasted 77 samples. The foot's world Z
crossed 0.1 m while planned for stance at step 3232. Its Cartesian
tracking error first crossed 0.1 m at 3667, before the failed read at 3739.
The largest R2 sideways target speed was 1.30 m/s, versus 0.248 m/s in a
healthy feasible run. The eventual held sample rejected a swing R2 tibia at
10.0015 rad/s (retry 10.0494) against the unchanged 10 rad/s WORLD_ALIGNED
guard; the femur was already at −8.66 rad/s with −0.975 rad target error.
There were five unique contacts, but only 8 and 6 solver iterations on the
held attempts. A preceding NCP failure did recover; this held decision was
`SpeedLimit`, not ADMM exhaustion. The contact set may amplify the rate, but
this capture does not show redundant contact *initiating* the failure: large
roll and failed load transfer preceded the large tracking error and hold.

Both named `locomotion_regression_suite_stress` and
`locomotion_regression_suite_long_walk_tilt_safety` CTests passed with the
screen off and on after the
seeded campaign. The [A9 machine-readable report](contact-snapshots/locomotion-rare-failure-seeded-20260923.json)
records hashes, acceptance metrics and the preserved raw replay paths. The
first-hold filter and replay timeline analyzer are documented in the
[server README](../hexapod-server/README.md).

**Decision:** leave the clearance screen opt-in and the rigid Pinocchio solver
as the production default. Do not raise the angular-speed guard or retune
friction, torque, gait or safety thresholds to make the deliberately
aggressive input complete. The remaining qualification is the ten-minute
feasible-gait soak and 240 Hz p99, plus a useful-direction progress measure;
the 100-seed result does not substitute for those gates. If the aggressive
diagnostic is revisited, investigate a capacity-aware bound on lateral
swing-target velocity/load transfer as a separate one-lever screen.

## Batch A10 — matched useful-direction progress (2026-09-24)

The user chose to skip the ten-minute soak for now. To answer whether the
clearance screen improves *useful* travel rather than merely increasing total
path length, the full-profile compass cases now emit a diagnostic-only
`directional_progress` object. For consecutive valid WALK samples within one
phase, it projects measured world-body displacement onto the requested
body-frame heading rotated by current body yaw. It also records governor-scaled
requested distance, absolute orthogonal travel, and the fraction of planned
swing samples with raw foot contact. This is not a new pass/fail gate; the
contact fraction is a proxy, not a measured toe-drag distance.

Five matched screen-off/on runs per direction used the same rebuilt binaries,
with off/on order alternated between repetitions. All **60/60** short cases
passed existing gates, with zero held samples and no faults. In every one of
the 30 pairs, the screened case made more command-aligned progress. The
[machine-readable A10 report](contact-snapshots/locomotion-directional-progress-20260924.json)
contains all paired observations, binary hashes, and metric definitions.

| Direction | Median useful progress off → on | Median gain | Planned-swing raw contact off → on |
|---|---:|---:|---:|
| Forward | 0.185 → 0.207 m | +11.9% | 33.4% → 30.5% |
| Reverse | 0.186 → 0.207 m | +11.6% | 33.8% → 30.3% |
| Strafe left | 0.148 → 0.167 m | +12.8% | 31.2% → 27.6% |
| Strafe right | 0.144 → 0.166 m | +15.2% | 31.2% → 30.4% |
| Diagonal forward-left | 0.174 → 0.200 m | +14.9% | 34.0% → 29.4% |
| Diagonal forward-right | 0.172 → 0.198 m | +15.4% | 33.6% → 29.1% |

Median governor-scaled requested distance stayed near 0.377–0.379 m in
every direction and did not increase with the screen. Thus the measured gain
is not explained by a larger governed request. The smallest paired gain was
8.3%, so the ≥10% campaign criterion is met by **direction medians**, not by
every individual run. All existing foot-height and tracking gates passed;
the worst observed contact-tracking error was 94.0 mm and minimum measured
foot world Z was 16.7 mm. Strafe-right median absolute orthogonal travel
increased slightly (14.5 → 14.7 mm), despite greater useful progress.

The frozen v16 exact-command replay at 240 Hz also passed: 720 frames, zero
held/unsupported/read failures, and 0.820 ms physics-step p99 against the
4 ms limit. This timing measures the simulator on frozen commands; the
controller clearance screen is **not** exercised by that replay, so it is not
an end-to-end screened-controller performance result.

**Decision:** the useful-direction selection screen is positive, but keep the
clearance feature opt-in. The skipped endurance soak leaves its default-
promotion reliability gate unverified; neither the solver mode nor any
production gait or safety threshold changes in this batch. A later release
decision should explicitly accept that remaining risk or run the soak, rather
than silently treating short-case and frozen-replay passes as equivalent.

## Batch A11 — default selection (2026-09-24)

At the user's direction, the post-reach contact-referenced swing-clearance
correction is now **enabled when the environment variable is unset**. An exact
`HEXAPOD_SWING_CONTACT_CLEARANCE_SCREEN=0` retains the former path for A/B
diagnosis; `=1` also enables the new default. The change is a default switch,
not a new trajectory, solver, actuator, or safety limit. Earlier batch entries
describe the defaults *at the time of those experiments*; A11 supersedes their
opt-in decision.

This promotion accepts a specific evidence gap: the user chose not to run the
ten-minute feasible-gait soak. The 100-seed, 60-second feasible-walk campaign
and A10 short-run directional gains support the switch, but they cannot prove
the missing endurance gate. Keep the old 0.6 m/s stress input separate from
feasible walking and do not relabel a fault-positive test to hide a miss.

With the variable **unset**, seven focused CTests passed: sequential
`physics_sim_walk_distance`, `body_controller_velocity`, canonical locomotion,
long-walk stress, tilt-safety, and both motion-performance tiers. A one-run
forward comparison passed in all three settings with zero held samples:
unset progress 0.208 m, explicit `=1` progress 0.210 m, and opt-out `=0`
progress 0.187 m. Those live numbers vary slightly between runs; they confirm
the default follows the enabled path, not bit-for-bit replay equivalence.
Eleven further default-on CTests passed: v16 exact replay at 200/120/240/480 Hz,
60-second stand, walk entry, walk stability, oblique clearance, slow-forward
and WAVE clearance, and static tripod support. Thus the focused default-on
set is **18/18** green.
The full repository verification suite and the ten-minute soak were not run
for this default switch.
The focused run used motion-suite SHA-256 `7c7e99037b68206f7efcde9dc058280e46bae8ebd1168cc87cb2fcb72edc2167`,
walk-distance SHA-256 `cf6be2afc8479364ec9f3c9c4fe6beaea04b4d6b63be5334b999faedf4583872`,
canonical-suite SHA-256 `c9d0e64442170aabfffadff1dace472fba6747211d8f4842fb022f766cd82676`,
and simulator SHA-256 `386db54c80feb2926530645002634fbaef6feb0f793f61465aaf4231489bd317`.

## Batch A12 — start live visualiser command qualification (2026-09-24)

The campaign checklist was reconciled with A1–A11 before starting this batch:
the A10 ≥10% useful-progress selection target is complete, the stride/cadence
sweep is a separate optional capacity experiment, and the post-default full
verification/ten-minute soak remain explicitly unrun. A1/A6 already measured
phase contact and physical sphere clearance, so the open swing item is a
*causal classification on the current default*, not a repeat of those traces.

The first command-channel defect was a `select()` wait of up to 750 ms inside
each visualiser button handler. The client now sends immediately, polls its
nonblocking socket during each frame, and accepts only `command_result`
packets from the configured endpoint whose `ref` matches an outstanding
request. It distinguishes pending from applied/rejected, ignores stale replies,
and reports a two-second timeout. A waypoint draft is cleared only after a
matching successful apply reply and only if it has not been edited since send.
The server already emitted apply-result replies; no server protocol change was
needed.

All **11/11** visualiser CTests pass, including a new fake-UDP test for
nonblocking send, stale-ref rejection, apply rejection and timeout. A local
headless interactive server in `sim` mode returned matching live socket replies
for `scenario.list`, `scenario.stop`, and `motion.set` (idle). This verifies
the transport and apply path, **not** a user click inside the WSLg window.
Remaining A12 work: visually exercise List/Run/Stop, click-to-goal, waypoints,
and idle motion in the local stack; verify authority changes and gamepad
restoration; confirm the UI stays responsive while an endpoint is absent.
The separate [Control Room usability campaign](VISUALISER_CONTROL_ROOM_CAMPAIGN.md)
tracks these UI gates and the confirmed unsupported Stop-motion payload.

## Batch A13 — native lockstep stride and WAVE liftoff (2026-11-08)

The census uses the promoted native controller and WSL plant settings at
0.14 m. It joins the raw foot sample to the command issued two bus steps
earlier. Forward, reverse, strafe, turn and WAVE completed the existing
short profiles. Phase-binned raw contact includes deliberate support
holds. FK height is a clearance proxy and is reported separately from
raw contact.

In steady 0.04 m/s WAVE, the middle and rear four feet hit horizontal
reach in 70–99% of stance samples. The two rear feet had effectively zero
remaining travel along the requested stance velocity from the first
quarter onward. The front pair retained over 130 mm in that direction at
late stance. The foothold trace now reports this signed-direction
annulus headroom at the emitted target and fixed height. It excludes
joint-limit, force and support-margin feasibility. Peak applied torque
utilization was 30.2% of stall in this run. That metric alone cannot
establish available torque at operating speed.

A separate placement screen moved anchors inward by up to 10 mm where
the predicted stance endpoint clipped. It reduced middle/rear clipping
to 40–82% but changed command-aligned WAVE collection from 90.84% to
90.77%. The experiment was reverted. More geometric headroom alone did
not recover useful stroke in this case.

Early WAVE swing combined a delayed vertical target with further plant
tracking lag. The swing arch already has zero endpoint slope. Removing
the phase warp from both ascent and descent improved aggregate
collection to 92.10%, but introduced third-quarter contact on leg 5
in 12% of its samples. The narrower **ascent-only** screen preserves
the XY path, apex and descent at the same input phase. The measured apex
rose by 0.7–2.6 mm across the six legs. First-quarter contact on legs 0
and 3 fell from 80% and 83% to 53% and 67%, respectively. Collection
was 91.13%, with zero source losses or faults. The original nominal
scenario also completed with the screen enabled, and six focused tests
passed. Keep the candidate opt-in with
`HEXAPOD_NATIVE_WAVE_VERTICAL_TIMING_SCREEN=1` until the result is
repeated for other WAVE directions and gait transitions.

The unmodified 60 s mixed-gait scenario selected the promoted lockstep
path and stopped at 12.390 s, before its WAVE segment. Its forward-to-
strafe transition requests 0.10 m/s laterally. Raw planar speed reached
0.254058 m/s and the matching estimate was 0.253317 m/s, outside the
0.25 m/s observer domain. Dispatch took 1.231 ms and the bus was healthy.
The next diagnosis is the transition's issued planar demand and
contact response. The observer limit stays part of the existing gate.

See the [trace and decision record](contact-snapshots/locomotion-native-stride-20261108.json).

## Batch A14 — fast strafe and mixed-gait transitions (2026-11-09)

The new lockstep `fast_strafe_entry` screen reproduces the first 21 s of
`05_long_walk_feasible_health.toml` and scores the entire 0.10 m/s strafe
segment against the existing 70% collection gate. It aligns each measured
sample with the command issued two bus ticks earlier.

In the original trace, the shaped lateral request settled near 0.093 m/s.
The 1.721× inverse response and accumulated correction issued up to
0.173 m/s of lateral foot-planner demand. This inverse response was
measured on signed 0.03 and 0.06 m/s steps. During the first strafe
support spell, lateral body speed continued to rise as the requested
foot demand was falling. On the rejected tick, contact contributed
0.022 m/s of lateral velocity and body-frame planar speed reached
0.255 m/s. Servo torque peaked at 14% of stall on that tick.

Limiting the extra feedforward to its calibrated span delayed the
original scenario failure from 12.390 s to 13.520 s. The retained
simulation-bundle rule also sheds the demand above the calibrated
reference as measured lateral speed in the requested direction exceeds
the extended reference. It can shed at most that uncalibrated increment.
Both rules act continuously at 0.06 m/s and preserve the existing
low-speed equations, signed operator request, integral feedback and
output slew limits. The reference probe keeps its original fit.

The initial 4.505 s comparison after strafe entry collected 91.96%
with the feedforward cap and 92.54% with the additional reduction.
Peak body-frame speed fell from 0.255 m/s to 0.231 and then 0.215 m/s.
The final 21 s screen collected 95.02% of the full nine-second strafe
request (0.855 m of 0.900 m), with peak body-frame speed 0.216 m/s,
1.36 mm/s velocity RMSE and no faults, bus failures or source losses.
The transition, turn-in-place and WAVE screens also passed.
During that strafe, legs 0 and 4 reported raw contact in 75% and 84%
of their first swing quarter. Every leg cleared contact throughout the
middle half of swing. The remaining clearance issue is concentrated
at liftoff and touchdown.

The original scenario cleared the strafe. It then failed 200 ms into the combined TRIPOD to
RIPPLE and 0.35 rad body-yaw-offset command. The raw speed was 0.249993
m/s and the observer estimated 0.250493 m/s, above its existing limit.
Keeping the original prefix and isolating either RIPPLE without the yaw
step or the yaw step in TRIPOD completed to 26 s. A 0.35 rad/s yaw-offset
slew moved the failure to 21.910 s. Using the chassis as the stance yaw
pivot as well moved it to 22.925 s. Both trials still exceeded the
velocity envelope and were removed.

Reducing the RIPPLE lateral request from 0.07 to 0.05 m/s cleared the
transition with the same yaw offset in a 26 s diagnostic variant.
Removing only that yaw offset from the 60 s scenario let it reach
34.970 s. It then exceeded the envelope during reverse WAVE with its
-0.30 rad yaw offset. These are diagnostic variants of the scenario.
Zeroing every yaw offset let it reach 36.655 s, still in reverse WAVE.

An isolated 0.05 m/s reverse WAVE with zero yaw offset reproduced the
fault at 9.015 s, about six seconds after walk entry. The earlier
ascent-only WAVE screen moved the fault to 9.660 s. The standalone
`wave_reverse` lockstep trace also fails, at 16.150 s on the harness
configuration. Around the failing support exchange, leg 4 first contacts
the floor with 56 mm of longitudinal error against the applied command
and 64 mm against the newly issued command. Its target keeps
moving rearward as the fused contact becomes confirmed. The chassis
reverses from -0.091 m/s to +0.236 m/s in 75 ms, opposite the request.
The last seven ticks add 64 mJ of mechanical energy, with 72 mJ of
reported actuator work. Contact penetration stays near 0.3 mm. The
terminal-swing handoff is now an isolated screen.

Using measured XY during terminal swing after contact completed the 23 s
harness screen with 94.6% collection and a 0.247 m/s world planar peak.
The same rule still failed through the scenario launcher at 9.690 s
on a different support exchange. In the launcher baseline the original
handoff kept six contacts while longitudinal demand reached -0.282 m/s
and the body moved forward. Leg 4 stayed in contact from 8.440 s through
the entire scheduled swing and the fault at 9.015 s. The baseline thus
covers both a newly loaded toe in the harness and a toe that never lifts
in the launcher. Over the 48 launcher swing ticks, body-relative foot
Z spanned 21.2 mm in applied targets and 6.5 mm in measured FK, with
contact on every tick. A fixed contact can move in body coordinates as
the chassis moves. Freezing the swing plan at liftoff alone,
with the existing joint slew and no Cartesian clamp, moved the launcher
fault earlier to 7.460 s. Keeping the stance-duration integral and
removing the instantaneous longitudinal correction for WAVE delayed
failure to 14.375 s, where raw speed still reached 0.257 m/s. All three
screens were removed. The fast-strafe correction is the retained change.

The next comparison should keep the same command prefix up to the
failing support exchange and vary only the loaded swing-to-stance
transfer. Measure the applied FK step, foot slip,
wrong-way velocity, and actuator work over that exchange. This separates
the touchdown transient from the different gait history created by
enabling a change at walk entry.

Reproduce the fast-strafe screen from the repository root after building
the server tests and physics simulator.

```bash
source scripts/lib/pinocchio_env.sh
hexapod-server/build-tests/test_physics_interval_source --physics-lockstep-smoke \
  hexapod-physics-sim/build/hexapod-physics-sim fast_strafe_entry
```

Use `wave_reverse` in place of `fast_strafe_entry` for the isolated
reverse failure. Set `HEXAPOD_NATIVE_MOTION_TRACE` to a new filename
to include per-tick foot, contact and actuator data.

Evidence and reproduction logs are in
`/home/volly/pico/hexapod-evidence/native-fast-strafe-20261108-01`.

## Batch A15 — reverse WAVE support exchange (2026-11-09)

The stock scenario launcher reproduced the isolated reverse failure at
9.015 s with physics contact, foothold and motor traces enabled. Leg 4
was scheduled to lift at 8.670 s. The liftoff gate kept it in stance for
100 ms and then released it at phase 0.890, even though the support
clearance was still -11.7 mm. Leg 5 was still airborne. By release the
swing clock had already reached 39% of its scheduled interval.

The aligned collision-sphere trace shows contact on all 48 swing ticks.
Normal impulse divided by tick duration was 3.8–6.7 N and peak clearance
was 0.008 mm. The emitted Cartesian target requested up to 46 mm of
clearance after subtracting the sphere radius. That number precedes IK
and joint slew. Motor records after release had zero saturated requests,
with peak requested/available torque ratios of 0.48, 0.094 and 0.103 for
coxa, femur and tibia. This exchange calls for earlier usable lift and
clean transfer of the foot reference.

| Change | Reverse WAVE launcher outcome |
| --- | --- |
| Keep leg 4 in stance through the missed swing, at the recorded release | The simulator foot trace was identical through sequence 1755. The 9.015 s fault cleared and a later one occurred at 10.145 s. |
| Skip late swings whose liftoff check still reports unsafe | The fault moved to 11.430 s. A different leg stayed in contact through a swing for which the liftoff check gave permission. |
| Existing load-aware slowdown | The fault moved to 12.215 s. |
| Wait briefly for the preceding foot after its nominal touchdown | The fault moved to 12.040 s while the next leg was still held in stance. |
| Start leg 4's next stance at measured XY, at the recorded handoff | The simulator foot trace was identical through sequence 1783. The original fault cleared and a later one occurred at 13.285 s. |
| Start every eligible WAVE stance at measured landing XY | The 23 s reverse harness passed at 99.1% collection. Forward WAVE passed at 98.3%. The launcher still failed at 17.390 s. |
| Hold horizontal swing at measured FK until unload | The launcher failed at 9.935 s and the harness failed too. Combined with the landing anchor, the launcher failed at 6.830 s. Both changes were removed. |

The sequential schedule places the two rear legs consecutively and the
two front legs consecutively. With either same-end pair missing, the
nominal support hull ends at the chassis centre, before the required
margin and inset. An alternating-side order with no consecutive legs
at the same longitudinal station raises the minimum nominal adjacent-pair
exclusion margin from 0 to 99 mm at 0.14 m. This is a geometric screen
for ordering, with measured support and load still checked at runtime.

The interleaved order completed both 23 s launcher runs. In the second
run, the 30 Hz telemetry collected 1.007 m of roughly 0.999 m requested
over its sampled walking window, with peak sampled planar speed
0.172 m/s. The
reverse lockstep harness collected 95.7% with 0.117 m/s peak world
planar speed. Forward WAVE collected 90.3%. Neither harness run had
a fault, bus failure or source loss. At the matched 9.015 s cutoff,
contact occupied 10.3% of scheduled middle-half swing ticks with the
interleaved order, versus 28.6% in the sequential baseline. With the
interleaved order, 56 of 88 completed swings in the whole run showed
more than 1 mm of physical clearance in that middle half. The order
is available as `HEXAPOD_NATIVE_WAVE_INTERLEAVE_SCREEN=1` for native
simulation. Sustained clearance is still an open gate.

Adding the existing ascent-only screen also completed the launcher run.
It lowered mid-swing contact in the matched opening to 6.4%, but
raised whole-run mid-swing contact from 36.2% to 38.4% and reduced
mid-swing clearance above 1 mm from 56/88 to 52/87 completed swings.
Keep the order and ascent screens separate. Six focused CTests passed.

To reproduce the order screen, use the `wave_reverse` harness command
from A14 with `HEXAPOD_NATIVE_WAVE_INTERLEAVE_SCREEN=1`. Keep
`HEXAPOD_NATIVE_WAVE_VERTICAL_TIMING_SCREEN` unset for this comparison.

Evidence is in
`/home/volly/pico/hexapod-evidence/reverse-wave-support-exchange-20261109-01`.

## Batch A16 — RIPPLE and body-yaw transition (2026-11-09)

The original scenario still stopped at 21.200 s with the WAVE screen
enabled. The RIPPLE blend starts at 21 s. In the 200 ms lead-in to the
fault, the leg 3 target stepped 59.9 mm on changing to swing. Leg 0
later left its stance hold while still in contact and with a -201 mm
exclusion clearance. Its emitted Cartesian target stepped 82.5 mm.
This was the command applied to the rejected physics sample.

Retaining leg 0 until its existing support check allowed lift reduced
that step to 0.85 mm. The physics foot records were identical through
sequence 4240. The modified sequence 4241 still failed, with raw
planar speed 0.252 m/s. The hold rule was removed. The final target
step alone does not account for the speed already accumulated during
the transition.

The sequential RIPPLE offsets move three legs backwards relative to
the old TRIPOD phases during the blend. The interleaved offsets keep
each TRIPOD group in its half of the cycle and advance all phase
offsets by 0–1/3 cycle. The existing blend duration and support limits
remain in force for that screen.

With both order screens enabled, the original scenario passed the
RIPPLE transition and its complete nine-second segment. The sampled
velocity integrated to 0.677 m, or 108% of the requested lateral
travel over the telemetry interval. The scenario next stopped at
30.825 s during reverse WAVE with a -0.30 rad body-yaw offset. A
previously held leg had passed its liftoff check at 30.685 s, then
stepped its emitted target by 99.7 mm. This leaves a continuity
problem even when the release passes the support gate.

Holding the preceding 0.35 rad yaw offset through the reverse WAVE
segment moved the failure to 34.030 s. The yaw-offset step changes
the onset, and an overspeed can still occur with a constant offset.
The next matched screen should preserve the planted foot reference
at a delayed release and fit the swing into the time that remains.

The RIPPLE order remains an independent native simulation opt-in
under `HEXAPOD_NATIVE_RIPPLE_INTERLEAVE_SCREEN=1`. This batch left
the reverse WAVE segment open.

Evidence is in
`/home/volly/pico/hexapod-evidence/ripple-yaw-support-20261109-01`.

## Batch A17 — delayed WAVE swing continuity (2026-11-09)

At the 30.685 s release, 38.2% of the scheduled swing had elapsed.
The trial started the swing at the last emitted stance target in
the swing frame. It reused the Bézier planner, scaled the horizontal
travel budget and lift by the remaining fraction, and seeded the
next stance from the resulting horizontal endpoint.

| Screen, with both interleaved orders | Original scenario outcome |
| --- | --- |
| Retimed only the recorded leg 3 release | Physics foot records matched through sequence 6138. The target jump at sequence 6139 fell from 99.7 mm to below trace precision. That foot still carried load. The scenario reached 37.825 s before a later touchdown overspeed. |
| Retimed all delayed WAVE releases | All ten recorded release ticks were continuous. The run reached 38.840 s and collected 89.6% of requested reverse travel over the sampled WAVE window. The final forward surge reached 0.266 m/s raw planar speed. |
| Earlier ascent on retimed swings only | The scenario stopped at 35.135 s. The earlier-ascent change was removed. |
| Retain held stance while the liftoff check still denies release, then retime if released | The scenario stopped at 30.565 s. Three safe releases were retimed before the fault. The hold extension was removed. |

In the all-release run, six of the ten retimed starts still failed the
support check. The final release had -13.6 mm clearance against that
check. The comparison separates discontinuous release targets from
permission to leave support. Retaining the held foot changes the
subsequent load exchange and did not clear the scenario. The all-release
trace shows longitudinal velocity changing from -0.084 to +0.186 m/s
in about 105 ms while reverse remained requested.

The wrong-way feedback screen limits the immediate longitudinal
correction to its zero-speed value while motion opposes the request.
The integral still sees the signed error. Applying the bound only
at the late surge kept the physics trace identical through sequence
7753 and still failed at 38.840 s. Enabling it throughout WAVE
together with the retimed releases completed the full 60 s scenario.
All six walking segments exceeded 70% collection in the launcher
telemetry. Reverse WAVE collected 80.5% and its sampled planar
speed peaked at 0.243 m/s. Of 40 completed reverse-WAVE swings,
32 showed more than 1 mm of actual sphere clearance in the middle
half. Seven of the eight clearance misses followed a delayed
release, and seven occurred on the front pair. The full scenario
clears the fault and progress gates with this opt-in combination.
Sustained clearance remains open.

The first cleaned-up build repeated the 60 s pass with all 12,000
physics foot records identical. The isolated reverse launcher
exposed a regression at 17.525 s when the combination was enabled
for WAVE entered from STAND. The retained opt-in is therefore
limited to WAVE entered while already walking in another gait.
Direct walk entry continues to use the interleaved order alone.
The scoped build completed the 23 s isolated reverse run with all
4,600 foot records identical to the interleaved baseline. It also
repeated the 60 s mixed pass with all 12,000 foot records identical
to the earlier passing build. Seven focused CTests passed,
including the delayed-release geometry and signed feedback checks.

To view the scenario from the repository root with the rebuilt stack:

```bash
HEXAPOD_NATIVE_WAVE_INTERLEAVE_SCREEN=1 \
HEXAPOD_NATIVE_RIPPLE_INTERLEAVE_SCREEN=1 \
HEXAPOD_NATIVE_DELAYED_SWING_SCREEN=1 \
  scripts/run_physics_stack.sh --skip-build --controller-optional \
    --scenario hexapod-server/scenarios/05_long_walk_feasible_health.toml
```

Evidence is in
`/home/volly/pico/hexapod-evidence/delayed-swing-replay-20261109-01`.

## Batch A18 — receiving support and front-foot clearance (2026-11-09)

The passing A17 trace contains eight reverse WAVE swings with at most
1 mm of clearance in the middle half. Seven follow a support hold.
The front-right foot also misses one full 200 ms swing despite a
73.9 mm emitted clearance request. It averaged 6.6 N of normal load
over that swing. The emitted request precedes IK and joint slew.

In one delayed exchange, the front-left foot was already scheduled
in stance but physically 6.5 mm above the floor. Its emitted target
was 13.1 mm above the floor. The front-right foot carried 5.45 N at
the paired sample, and the support check denied lift. Ground-referenced
stance lowering used each receiver's last measured contact height
and the existing 14 mm touchdown extension as the world-Z bound.

| Screen, with the A17 opt-ins | Clearance and scenario outcome |
| --- | --- |
| Lower only the receiving front-left target in the matched exchange | The receiving foot reached the plane and the support check cleared. The outgoing foot unloaded and reached 2.8 mm of clearance late in swing. The mid-swing gate still missed. The later TRIPOD segment stopped at 40.045 s. |
| Lower scheduled stance targets before reach projection throughout WAVE | Across the comparable opening through 38.840 s, 33/37 swings cleared 1 mm in the middle half versus 31/39 in A17. The front-right foot cleared 6/6 versus 3/7. Scheduled middle-half contact fell from 29.6% to 21.3%. The run stopped at 38.785 s after a forward surge. |
| Apply reachable vertical lowering after stance projection | The original 60 s scenario completed. Reverse WAVE cleared 36/40 swings, up from 32/40 in A17. The front pair cleared 11/13, up from 6/13. Reverse collection rose from 80.5% to 86.4% and sampled planar peak fell from 0.243 to 0.183 m/s. All six segments cleared 70% collection. |

The reach projection could shift the horizontal target while lowering.
One such shift reached 7.3 mm near the later fault. The retained trial
lowers only as far as the already-projected XY target can reach. The
opt-in is `HEXAPOD_NATIVE_WAVE_RECEIVING_SUPPORT_SCREEN=1`, used
with the A17 flags and the same gait-to-gait scope.

The normal launcher repeated the 60 s pass with all 12,000 physics
foot records identical to the first vertical-only run. The 23 s
isolated reverse launcher also passed with 4,600 foot records
identical to its A17 baseline. Seven focused CTests passed.

The four residual misses include two complete swings. A 37.2 s
prefix with faster diagnostics captured three of the misses.
Commands were joined by their planned FK and paired with the
physics records two bus steps later. The values below are peak
clearance within each sampled swing.

| Leg | Planned / post-IK | After joint limiting | Actual toe |
| --- | ---: | ---: | ---: |
| Rear-right | 29.2 mm | 11.8 mm | 0.42 mm |
| Front-right | 63.4 mm | 6.1 mm | 0.95 mm |
| Front-left | 14.7 mm | 13.3 mm | -0.05 mm |

At the front-right requested apex, the final joint target
corresponded to a toe 8.0 mm below the plane. The wire targets
were changing by 0.020 rad per 5 ms, at the configured 4 rad/s
slew limit. No motor torque saturation was recorded across
these three windows. The front-left retained nearly all of its
commanded apex after limiting and stayed in contact, so it
needs a separate tracking and load-transfer check. The next
front-right experiment should give lift priority over horizontal
travel within the existing joint-rate envelope.

Evidence is in
`/home/volly/pico/hexapod-evidence/wave-front-clearance-20261109-01`.

## Batch A19 — lift priority inside the joint-rate envelope (2026-11-09)

The WAVE screen compares the usual slew-limited joint target with
a target that keeps the last commanded world XY and aims for the
planned world height. The second target is solved with the existing
IK and passed through the same servo-rate clamp. It can replace the
ordinary target during the first half of a planned swing if the
foot is still in contact, liftoff is allowed, and its predicted
toe height is higher. Downstream link, tracking and slew guards
still apply.

The matched front-right replay first changed physics sequence 7132.
It selected twelve lift-priority commands with median 2.09 mm
extra predicted rise per selected tick. Physical mid-swing clearance
rose from 0.02 to 11.67 mm. The original scenario completed and
reverse WAVE collected 84.9%. The total middle-half clearance count
stayed at 36/40 because a later swing on the opposite foot missed.
Middle-half contact fell from 21.8% to 20.0%.

Allowing priority on every eligible lift, even when the usual
joint target already raised the toe, selected 116 commands.
The run completed but clearance fell to 36/42 swings. The
matched front-right baseline showed that the normal bounded
command moved the toe down on 17 sampled ticks with an upward
planner request. The retained rule intervenes only when the
normal bounded command fails to raise the toe at all.

That narrower screen selected 56 commands, completed the full
scenario, and cleared 37/40 swings. Middle-half contact fell
from 21.8% to 16.1% and the front-right foot cleared all 7 swings.
Reverse WAVE collection fell from 86.4% to 79.9%, above the
existing 70% gate. The sampled reverse-WAVE peak stayed at
0.183 m/s. The switch is `HEXAPOD_NATIVE_WAVE_LIFT_PRIORITY_SCREEN=1`
with the A18 and A17 flags. It is scoped to native simulation
WAVE with a body yaw offset.

The final launcher run reproduced all 12,000 physics foot records
from the narrow trial. The 23 s isolated reverse run passed and
matched all 4,600 baseline records. Eight focused CTests passed.
Capacity telemetry covered 54 of the 56 selected commands and
confirmed the 4 rad/s command bound within trace precision.

The residual front-left miss followed a 110 ms support hold
and averaged 3.4 N normal load across its swing. The rear-left
and middle-left misses averaged 0.1 and 0.4 N. None of these
three swings triggered the lift-priority rule.

Evidence is in
`/home/volly/pico/hexapod-evidence/wave-vertical-priority-20261109-01`.

## Batch A20 — front-foot load transfer and the remaining drag (2026-11-09)

The A19 front-left miss started while the front-right foot was
scheduled to support but was 1–2 mm above the plane. Its retained
contact height was within 0.5 mm of the plane. The stance target had
already used the full 14 mm lowering allowance and was still 4–5 mm
above the plane. The additional lowering fit at the existing stance
XY. This was an exhausted lowering allowance during the exchange.

| Trial | Front-right regained contact | Front-left hold / mid-swing clearance | Full scenario |
| --- | ---: | ---: | --- |
| A19 reference | 35.185 s | 110 ms / 0.29 mm | Passed |
| Matched front-right only, aim at the recorded contact height | 35.090 s | 75 ms / 1.64 mm | Stopped at 36.855 s, raw planar speed 0.253 m/s |
| Aim at the contact height only while a loaded swing is held and a scheduled stance foot is airborne | 35.085 s | 70 ms / 1.15 mm | Passed |
| Close half of the remaining gap under the same gate | 35.160 s | 110 ms / 0.04 mm | Stopped at 38.120 s, raw planar speed 0.255 m/s |
| Full gated correction with a 20 ms release taper | 35.085 s | 70 ms / 1.15 mm | Passed, all 12,000 foot records identical to the untapered gated trial |

The full gated trial changed the front-right command for 14 ticks.
It increased reverse collection from 80.5% to 87.9% using
time-integrated command-aligned telemetry within the sampled WAVE
window. All six segments stayed above 70%. It cleared 36/39 swings
versus 37/40 in A19 and raised middle-half contact from 16.1% to
18.8%. Two later swings stayed loaded, the right middle at 5.2 N
mean and the front-right at 8.1 N mean. The earlier support transfer
solved the local miss but moved the dragging elsewhere in the route.
The extra lowering experiments were removed. The rebuilt server and
simulator matched the A19 binary hashes, and the restored 60 s run
reproduced all 12,000 A19 physics foot records.

A 200 Hz diagnostic capture reproduced all 7,440 A19 physics foot
records in a 37.2 s prefix. The issued toe peaks below use FK of the
final joint targets in the same estimated body pose as the planner.
The actual peak uses the simulator's collision sphere.

| A19 swing | Planned peak | After joint limiting | Actual peak | Mean normal load |
| --- | ---: | ---: | ---: | ---: |
| Rear-left | 28.3 mm | 17.5 mm | 0.59 mm | 0.11 N |
| Middle-left | 31.1 mm | 9.3 mm | 0.01 mm | 0.41 N |
| Front-left | 14.6 mm | 13.0 mm | 0.56 mm | 3.38 N |

At the middle-left planned apex, the final joint target still put the
toe 1.7 mm below the plane. Its peak issued clearance came 60 ms
later. The rear-left already received 14.2 mm of issued clearance
at its planned apex, yet measured clearance was 0.15 mm then.
Over 80 ms of rear-left ascent, the femur moved 0.130 rad against
0.303 rad commanded while the motor trace classified it as unloaded.
Neither swing saturated motor torque in the recorded substeps.
Trace the middle-left's final rate allocation at the apex and the
rear-left's joint response to the issued lift separately. Any
further receiver change should be judged across the complete WAVE
segment because bringing one leg down earlier changed later support.

Evidence is in
`/home/volly/pico/hexapod-evidence/wave-support-transfer-20261109-01`.

## Batch A21 — swing joint allocation and actuator response (2026-11-09)

A stage-by-stage replay isolated the middle-left clearance loss to the
first joint-rate clamp. At the planned apex, the IK request was
31.1 mm above the floor and the bounded toe was 1.73 mm below it.
The measured-error guard, near-cap snap and final clamp all left that
command unchanged. The femur and tibia were both at 20 mrad per 5 ms
tick. At the recorded pose the femur step on its own would raise the
toe 1.67 mm, the tibia step would lower it 0.52 mm, and the full
bounded step raised it 1.09 mm.

| Matched middle-left trial | Local result | Full scenario |
| --- | --- | --- |
| Pause the downward-contributing joint while the bounded toe is below the observed toe | 11 selected ticks. Issued apex-time clearance rose from -1.73 to +6.05 mm. Physical middle-half peak stayed at 0.01 mm. | Passed. 35/39 swings cleared versus 37/40 in A19. |
| Move that joint toward its measured angle inside the same slew envelope | 10 selected ticks. The physical middle-half peak reached 0.07 mm. | Stopped at 38.360 s after raw planar speed reached 0.257 m/s. |
| Same error reduction with early unconfirmed touchdown phase advance suppressed | Physical peak stayed at 0.07 mm. | Passed. 35/40 swings cleared. |

The middle-left tibia already carried 0.32 rad of tracking error as
the swing began. Pausing new increments therefore left existing motor
effort in that direction. The error-reduction trial also exposed an
interaction with the touchdown predictor. At 36.110 s a raw contact
flicker produced an unconfirmed `ExpectedTouchdown` phase and advanced
the evaluated swing from 0.452 to 0.957. The next requested toe height
fell from 28.5 to 0.9 mm. This was phase advance from a candidate
contact. The matched guard blocked that advance until the existing
late-swing window, preserving the raw-contact and support checks.
The command and phase edits were removed after they failed clearance.

On the rear-left, an isolated replay of the nominal 25 rad/s,
critically damped position loop driven by the logged targets moved
the femur 0.220 rad in 103 ms. The full plant moved 0.194 rad against
0.383 rad commanded. The isolated and full trajectories differed by
0.013 rad RMS over that window. This places most of the lag in the
nominal tracking response over that swing.

Two separate timing trials capped WAVE frequency to provide a nominal
minimum swing duration while holding duty factor and step length
request fixed. The middle-half contact denominator is the number of
sampled ticks in that phase window.

| Nominal swing floor | Middle-half contact | Swings cleared | Scenario |
| --- | ---: | ---: | --- |
| A19 reference | 158/984, 16.1% | 37/40 | Passed |
| 260 ms | 194/1006, 19.3% | 29/33 | Passed with 83.0% sampled reverse collection |
| 280 ms | 122/978, 12.5% | 28/30 before the stop | Stopped at 38.745 s, raw planar speed 0.260 m/s |

In the 280 ms trial the front-left foot touched down around
38.620 s and took roughly 5 N over the next 60 ms. Actual
longitudinal speed went from -0.090 to +0.093 m/s as the foot
planner's longitudinal demand stayed negative. This timing change
improved parts of the route and reintroduced the wrong-way surge.
Both swing-duration floors were removed.

The next targeted experiment is a lift waypoint at safe swing release.
Score its feasibility from the previous issued joint angles and the
measured angles and rates. Fit ascent and touchdown into the existing
swing slot under the 4 rad/s command limit, with the option to shorten
that foot's horizontal stroke. In a free-joint screening model with
the recorded body pose and the original issued landing angles still
reachable, a sampled rear-left path predicted 1.9 mm clearance at the
first quarter and 9.0 mm at mid-swing in separate searches. The
middle-left samples stayed below the plane at both checkpoints.
The model omits contact and articulated coupling. Use it to select a
rear-left live trial first and compare predicted and measured toe rise.

The restored build matched the A19 server and simulator hashes, and
the full 60 s replay reproduced all 12,000 A19 foot records.

Evidence is in
`/home/volly/pico/hexapod-evidence/wave-swing-rate-allocation-20261109-01`.

## Batch A22 — lift waypoint and touchdown load transfer (2026-11-09)

The three matched replays start on the same rear-left swing.
The first two follow the A21 rate samples to the selected lift
waypoint and then return to the original issued landing angles.
The third allocates bounded joint motion to ascent and rejoins
the original issued angles and predicted motor positions at the
baseline contact sample. The free-joint planning model allows a
residual predicted landing rate difference of up to 0.22 rad/s.
The normal support checks, joint slew, near-cap and tracking guards
still apply to the issued commands.

| Matched replay | Rear-left middle-half peak | Rear-left middle-half contact | First contact after the peak | Full scenario |
| --- | ---: | ---: | ---: | --- |
| A19 reference | 0.59 mm | 4/20 | 31.645 s | Passed, 37/40 swings cleared |
| Mid-swing waypoint | 7.20 mm | 0/20 | 31.685 s | Stopped at 38.305 s, raw planar speed 0.260 m/s |
| First-quarter waypoint | 4.18 mm | 0/21 | 31.645 s | Passed, 35/39 swings cleared, middle-half contact rose to 17.5% |
| Rejoin predicted joint positions at contact | 1.64 mm | 1/19 | 31.660 s | Stopped at 39.165 s, raw planar speed 0.254 m/s |

All three changed the same first physics step, sequence 6298.
Across 43 recorded rear-left command ticks per replay, the maximum
adjacent target rate was 4 rad/s within float trace precision.
At the 31.665 s comparison the first-quarter path placed the foot
about 19 mm from its baseline world XY. The third path was within
about 1.1 mm at that sample. Landing angles alone left a sizable
horizontal displacement in the first two replays.

### Why the small landing change still affected the route

Read-only accepted-substep journals reproduced the reference and
third-path physics records through the 39.5 s prefix or its stop,
respectively. The late forward acceleration began while WAVE was
still requesting reverse. It continued through the transition to
TRIPOD. The front-left foot made contact at about 38.98 s and became
the main source of signed forward ground impulse. Projected onto
each run's horizontal chassis heading at the start of the window,
the front-left contributed +0.722 N·s and did 0.344 J of actuator
work from 38.980 to 39.165 s. The corresponding reference foot
contributed -0.669 N·s.

The front-left coxa was carrying 0.313 rad of position error before
landing. Its speed fell from 3.89 to 1.55 rad/s in the first 5 ms,
reducing the damping term that had offset position drive. Requested
torque rose from 0.002 to 0.243 N·m while effective inertia rose from
0.00179 to 0.00197 kg·m². The existing 50 ms inertia blend then
increased the loaded torque as position error grew. By 39.040 s
the coxa was delivering 0.875 N·m. The toe's issued longitudinal
position was 73 mm behind its measured position in the body frame.

| Front-left coxa intervention on the third path | Signed forward impulse, 38.980–39.165 s | Full scenario |
| --- | ---: | --- |
| Before contact only | +0.272 N·s | Stopped at 39.240 s, raw planar speed 0.256 m/s |
| Before contact and through the first 60 ms of stance | -0.016 N·s | Stopped at 39.300 s, raw planar speed 0.267 m/s |

Both interventions moved the coxa command toward the measured angle
under the existing slew limit, while the femur and tibia kept their
normal targets. The longer intervention removed the original
forward impulse over the measured window. The same foot supplied
another +0.576 N·s from 39.165 to 39.300 s after the original
stance target resumed. The brief override postponed the fault.

There was also a separate target discontinuity at the gait change.
At 39.005 s the body yaw offset changed from -0.30 to +0.20 rad,
rotating the front-left planted target by about 62 mm in XY in one
command tick, before the workspace projection. The joint-rate
limit bounds the issued angle step. A large demand can still
accumulate when subsequent commands keep pushing toward the
rotated target on a loaded leg.

Blending the yaw request over the existing 350 ms gait-transition
interval reduced the 39.005 s target jump from 62.7 to 1.9 mm.
The combined trial still stopped at 39.285 s with raw planar speed
0.264 m/s. The next matched test should rebase the receiving stance
reference at confirmed touchdown along the offending horizontal axis,
retain the new reference for that stance spell and measure the signed
impulse, support margin, clearance and collection together. Start from
the measured touchdown geometry under the existing workspace and
joint-rate limits. Compare with the temporary override and keep the
other five stance references intact.

The replay interventions were removed. The server and simulator
matched their pre-batch hashes and the restored 60 s route reproduced
all 12,000 A19 foot records.

Evidence is in
`/home/volly/pico/hexapod-evidence/wave-lift-waypoint-20261109-01`.

## Batch A23 — measured stance references and wire rate mapping (2026-11-09)

The stance replay starts from the A22 rear-left waypoint with
near-baseline landing angles. At 39.005 s the front-left contact is
confirmed and the stance foot is receiving load. The intervention
changes its stored plant and stance references once, then runs the
ordinary stance integration, workspace projection and joint guards.
The signed impulse comparisons use the accepted-substep journal
projected onto the horizontal chassis heading at 38.940 s.

| Front-left rebase | Requested change in body XY | Signed forward impulse, 38.980–39.165 s | Scenario |
| --- | ---: | ---: | --- |
| A22 reference | — | +0.722 N·s | Stopped at 39.165 s, raw planar speed 0.254 m/s |
| Match measured X | +164 mm X | -0.181 N·s | Stopped at 39.170 s, raw planar speed 0.258 m/s |
| Match measured coxa angle, preserve the planned radius | +158 mm X, -73 mm Y | -0.119 N·s through the stop at 39.160 s | Stopped at 39.160 s, raw planar speed 0.261 m/s |
| Match measured XY | +164 mm X, -92 mm Y | -0.121 N·s through the stop at 39.160 s | Stopped at 39.160 s, raw planar speed 0.260 m/s |
| Preserve the last issued coxa direction and planned radius | +110 mm X, -77 mm Y | +0.125 N·s | Stopped at 39.355 s, raw planar speed 0.272 m/s |

The 164 mm discrepancy is between the measured toe and the unissued
Cartesian plan before workspace and joint-rate limits. The x-only
replay took the front-left's issued longitudinal error from -55 mm
at 39.000 s to +9 mm by 39.140 s. Its coxa torque went from +0.51
to -0.71 N·m across that interval and sideways tracking error reached
79 mm. The chassis changed from +0.023 m/s longitudinally at
39.063 s to -0.240 m/s by 39.168 s. Matching measured coxa or both
horizontal coordinates also reversed the original push and reached
the speed guard. The one-shot reference resets were removed.
Preserving the last issued coxa direction reduced the initial impulse
without reversing it. The foot supplied another +0.301 N·s from
39.230 to 39.305 s as the stance progressed. This trial used the
corrected rate mapping below and reproduced the original physics
trace until the first modified command at sequence 7803.

The simulator bridge had a separate coordinate inconsistency. Wire
positions and velocities are in the same simulator joint convention.
The coxa position map reverses the wire sign, while the receive path
formerly applied only the servo calibration sign to the rate. The
bridge now uses the derivative of the position map for received
rates and the same inverse for outgoing rates. The foot-speed
diagnostic also evaluates its Jacobian using mechanical angles and
rates, consistent with foot FK.

The 60 s A19 route reproduced all 12,000 physics foot records
with the corrected bridge. Four focused CTests passed, including
angle-derivative agreement for all six legs and a UDP stub that
exercises nonzero measured rates through the receive path.

The next experiment should track the coxa error as the foot takes
load and limit how quickly the stance command builds error in either
direction. Compare a continuous handoff with the one-time reference
resets using signed impulse and longitudinal speed across the entire
stance spell. The geometry and motor limits are the basis for that
comparison.

Evidence is in
`/home/volly/pico/hexapod-evidence/wave-stance-rebase-20261109-01`.

## Batch A24 — continuous coxa handoff (2026-11-09)

The matched replay uses the A22 rear-left lift and the corrected
wire-rate mapping from A23. It projects only the front-left coxa
target toward a symmetric tracking-error band each control tick
from late swing through the load transfer. The band is one nominal
motor time constant of configured joint travel, 4 rad/s divided by
25 rad/s, or 0.16 rad. The ordinary slew limit still applies, so the
issued error can temporarily exceed the band when the command cannot
reach it in one tick.

Starting the 40 ms fade at the next scheduled swing reduced the
front-left's signed forward impulse over 38.980–39.165 s from
+0.722 to +0.027 N·s. The next swing was scheduled at 39.175 s with
the foot still in raw contact. The correction faded while contact
persisted. By 39.300 s the coxa error had grown to 0.516 rad and
applied torque to 1.04 N·m. The run stopped at 39.345 s with raw
planar speed 0.276 m/s. The next trial keys the fade to measured
unload as well as the gait phase.

Waiting for both raw and fused contact to clear, and cancelling
the fade if contact returns during it, completed the original
60 s scenario. The front-left still reported raw contact at
39.840 s after the 39.175 s planned swing boundary. The fade completed
at 39.890 s. Every logged contacted tick kept the issued coxa
error within 0.16 rad to trace precision. Adjacent commands stayed
within 4 rad/s. The later forward impulse over 39.165–39.305 s
fell from +0.447 to +0.268 N·s and sampled planar speed around
the exchange peaked at 0.163 m/s. Reverse collection was 89.2%
and the following strafe collected 94.5%. All 49 completed strafe
swings cleared 1 mm in the middle half. The A22 WAVE clearance
count stayed at 37/42, including the repaired rear-left swing.

A state-based trigger allowed every native WAVE foot to arm in
descending, unloaded swing when it was following an oversized
coxa request that moved the toe along the commanded body motion.
It activated on five legs in the matched run, increased middle-half
contact from 17.7% to 27.3% and stopped at 39.370 s on the native
velocity estimate boundary. The same trigger without the A22
waypoint increased middle-half contact to 31.8% and stopped at
39.360 s. Applying the continuous limit to ordinary WAVE touchdowns
changed too many support exchanges.

The narrower trigger arms during a native-simulation WALK change
from WAVE when the yaw pose request changes too. It selects a foot
whose measured contact began within one motor time constant and
whose coxa command exceeds the error band. A support hold alone
cannot arm the controller. Once armed, the correction waits for
planned swing and measured unload without a support hold, then fades
over 40 ms. Contact returning during the fade restores the full
bound. Each output still runs through the joint-rate and tracking
guards.

In the A22 matched route this rule selected the front-left at
39.005 s and completed the scenario. Its signed forward impulse
over 38.980–39.165 s was +0.160 N·s, versus +0.722 N·s before the
correction. Reverse collection was 89.0% and the following strafe
collected 92.8%. The refactored implementation with the test-only
A22 perturbation reproduced all 12,000 foot records from that
successful trial. The rule without the perturbation left the
ordinary A19 route identical through all 12,000 records.

The narrow rule is available as the simulation opt-in
`HEXAPOD_NATIVE_WAVE_COXA_HANDOFF_SCREEN=1` with the A19 flags.
The runtime contains neither the A22 rear-left replay nor a fixed
leg index or timestamp. The matched route still has 37/42 WAVE
swings above the clearance gate, so the broader drag campaign
remains open.

The focused tests cover recent measured touchdown, continued loading
after scheduled liftoff, support holds, recontact during the fade and
a gap in the control timestamps. They also passed with the A23 wire
rate and UDP receive-path checks.

Evidence is in
`/home/volly/pico/hexapod-evidence/wave-coxa-handoff-20261109-01`.

## Batch A25 — ascent velocity lead (2026-11-09)

The rear-left miss is tracking lag. At its planned apex the issued toe
was already about 14 mm clear and the measured middle-half peak was
0.59 mm, with 0.11 N mean load and no torque saturation. A critically
damped position loop lags a ramp by `2ζ/ωn`, 0.080 s at the existing
25 rad/s natural frequency. The trial added that lead to the body-frame
vertical target during the ascent of a yawed native WAVE swing. The
addition was clamped to the planned apex and faded out over the same
lag, so the apex, descent, and both endpoints stayed on the committed
plan. Horizontal targets were unchanged. The contact-clearance lift
reference kept the unleaded profile. The A19 flag set was otherwise
untouched.

With the lead absent, the rebuilt server reproduced all 12,000 physics
foot records from the A24 ordinary route.

| Trial | Rear-left middle-half peak | Reverse-WAVE clearance | Scenario |
| --- | ---: | --- | --- |
| A24 ordinary | 0.59 mm | 37/40, middle-half contact 153/921 | Passed, reverse collection 80.5%, peak 0.183 m/s |
| Lead every yawed WAVE ascent | 14.7 mm | 31/41, middle-half contact 214/936 | Stopped at 39.550 s, estimated planar speed 0.254 m/s |
| Same lead only while fused contact remained | 13.9 mm | 34/41, middle-half contact 205/935 | Stopped at 39.390 s, estimated planar speed 0.252 m/s |

The first trial changed 884 ascent commands and the second 523. Both
left the loaded front-left and the rate-limited middle-left misses in
place. Reverse collection rose to 83.7% and 82.7%, and the sampled
reverse-WAVE peak stayed at 0.207 and 0.179 m/s. The extra lift on the
other feet increased middle-half contact, and both routes then crossed
the existing velocity boundary as WAVE handed to TRIPOD. Raw planar
speed at the two stops was 0.249 m/s. The lead was removed. The
restored server again reproduced all 12,000 pre-batch foot records,
and the existing swing-trajectory test passed.

The rear-left can clear when its own ascent is commanded one servo lag
earlier. Applying that lead to every yawed ascent, including every
foot that is still in contact, disturbs swings that already unload.
The next trial should select one swing whose issued toe is already
clear while the measured toe is still down, and score that swing
before enabling the lead for any other foot.

Evidence is in
`/home/volly/pico/hexapod-evidence/wave-ascent-lead-20261109-01`.

## Batch A26 — selective ascent lead (2026-11-09)

A25 left a clear local mechanism: the rear-left issued toe is already
about 14 mm clear at its planned apex while the measured middle-half
peak is 0.59 mm. This batch asked whether a selective lead could keep
that local gain without the route-level clearance loss.

The three residual A19 misses do not share one gate. During the
recorded windows the rear-left plan is already rising while fused
contact remains and load stays near 0.1 N. The middle-left plan also
rises while contact remains, but its post-slew FK stays below the
plane at the apex. The front-left stays held and loaded near 3–5 N
and only builds planned lift after mid-swing.

| Trial | Leads | Rear-left middle-half peak | Clearance | Route |
| --- | ---: | ---: | --- | --- |
| A19 / restored | 0 | 0.59 mm | 37/40, contact 153/921 | Passed, reverse 80.5% |
| Post-slew lead when limited FK is 5 mm above measured | 50 | 9.92 mm | 36/41, contact 201/911 | Passed, reverse 85.2% |
| Same with 10–18 mm ahead, or min 1 mm accept | 0 | 0.59 mm | 37/40 | Identical to A19 |
| Cartesian lead for every contacted ascent | 523 | 13.9 mm | 34/41 | Stopped at 39.390 s |
| Cartesian lead + coxa handoff | 523 | 13.9 mm | 34/41 | Stopped at 39.390 s |
| Cartesian lead only when planned lift ≥ 15 mm | 113 | 9.11 mm | 34/41, contact 229/927 | Passed, reverse 83.5% |

Post-slew “leads” that passed a 1e-9 height check were only micrometers
once the joints were already at the 4 rad/s slew limit. The 9.92 mm
rear-left peak in that trial was a route butterfly, not a controlled
lag catch-up. Real Cartesian leads do raise the rear-left, including
the late-ascent gate that finished the 60 s scenario, but every
variant that moved the rear foot also raised middle-half contact and
cut the whole-route clearance count. Pairing the contact-gated lead
with the A24 coxa handoff did not change the 39.390 s stop: the
handoff still does not arm on the ordinary A19 transition.

The lead code and helper were removed. The restored server reproduced
all 12,000 pre-batch foot records and the swing-trajectory test
passed.

Do not spend another batch on an ungated or lightly gated ascent lead.
The rear-left lag is real, but any lead that fires on other WAVE feet
trades one miss for several. The next batch should attack the
middle-left rate allocation or the loaded front-left exchange with a
lever that cannot raise a foot whose post-slew FK is already clear.

Evidence is in
`/home/volly/pico/hexapod-evidence/wave-selective-ascent-lead-20261109-01`.

## Batch A27 — lift when limited FK is below measured (2026-11-09)

The middle-left miss leaves the slew-limited toe below the plane at the
planned apex, so the narrow A19 lift-priority rule never fires: that
rule requires the ordinary bounded step to fail to raise the toe at
all. An opt-in screen preferred a lift-only IK step whenever the
limited FK was still below the measured toe during a yawed WAVE
ascent, then reapplied the ordinary slew limit.

| Trial | Interventions | Middle-left peak | Clearance | Route |
| --- | ---: | ---: | --- | --- |
| A19 reference | — | 0.01 mm | 37/40 | Passed |
| Below-measured lift priority | 43 | 0.02 mm | 26/30 before stop | Stopped during reverse WAVE at about 37 s |

The screen fired on four legs, not only the middle-left. Reverse
collection was still above 70% at the stop, but the physical
middle-left clearance did not move. The screen was removed. The
restored server again matched all 12,000 A19 foot records.

Together with A26, this closes the two obvious one-gate extensions of
A19: leading an already-clear issued toe, and forcing lift priority
when the limited toe is still below the measured one. Both disturb the
route before they clear the residual misses. The next batch should use
a matched single-swing replay that keeps the A19 foot-record identity
until the first modified command, rather than another whole-route
opt-in.

Evidence is in
`/home/volly/pico/hexapod-evidence/wave-lift-below-measured-20261109-01`.

## Batch A28 — matched rear-left ascent lead (2026-11-09)

A26 and A27 closed whole-route lead and below-measured lift-priority
screens. This batch used the A22-style matched method: lead only leg 1
inside the recorded rear-left window on the A19 route, with
`HEXAPOD_MATCHED_ASCENT_LEAD=rear-left`.

Sixteen lead commands fired on that foot only. The original rear-left
middle-half peak rose from 0.59 mm to 2.24 mm and the 60 s scenario
completed with all six segments above 70% collection. Whole-route
clearance still fell from 37/40 to 30/42 and middle-half contact rose
from 153/921 to 282/920. Changing that one early swing retimed later
support exchanges enough to create eleven new misses.

The matched lead was removed. The restored tree again matched all
12,000 A19 foot records. Ascent lead, selective or matched, is not a
retained clearance lever on this route. The working stack for a
complete mixed-gait walk remains the A19 opt-in set at 37/40 cleared
swings. Further clearance work should start from a support-exchange or
rate-allocation replay that preserves later A19 foot records, not from
another early-swing height lead.

Evidence is in
`/home/volly/pico/hexapod-evidence/wave-matched-ascent-lead-20261109-01`.

## Batch A29 — matched middle-left downward-joint pause (2026-11-09)

Following A28, clearance work moved to a matched rate-allocation replay
that must keep A19 foot records until the first modified command.
`HEXAPOD_MATCHED_DOWNWARD_JOINT_PAUSE=middle-left` paused any joint
whose increment lowered the toe on leg 3 inside the recorded
36.005–36.245 s window, and only while the limited FK remained below
the measured toe.

Fifteen pause commands fired on that foot only. The first physics
change was sequence 7203, after the rear-left and front-left miss
windows. The 60 s scenario completed with all segments above 70%
collection. Clearance stayed 37/40. Middle-half contact fell from
153/921 to 135/921 and reverse collection rose from 80.5% to 81.4%.
The middle-left middle-half peak moved only 0.01→0.02 mm.

The matched method is usable: one swing can be edited without the
route-wide collapse seen with ascent lead. Pausing the downward joint
still does not produce physical middle-left clearance, matching A21.
The pause was removed after the score. Next: a matched front-right
receiver lower for the A20 support exchange, which did raise local
front-left clearance when applied as a whole-route gate.

Evidence is in
`/home/volly/pico/hexapod-evidence/wave-matched-tibia-pause-20261109-01`.

## Batch A30 — matched front-right receiver transfer (2026-11-09)

`HEXAPOD_MATCHED_RECEIVER_TRANSFER=front-right` replayed the A20
gated receiver lower on leg 4 only inside the recorded front-left hold
window (absolute 36.032–36.202 s, scorecard 35.030–35.200 s). Fourteen
commands fired. Front-right contact moved from 35.185 s to 35.085 s and
front-left middle-half clearance rose from 0.29 mm to 1.15 mm, matching
the A20 gated trial.

The 60 s scenario still completed with all segments above 70%
collection, and reverse collection rose from 80.5% to 87.9%. Whole-route
clearance fell from 37/40 to 36/39. Two later swings stayed loaded: the
right middle at 5.2 N mean and the front-right at 8.1 N mean. First
physics change was sequence 7008. This is the same local win and later
drag shift A20 already rejected for a retained whole-route lever.

The matched transfer was removed after the score. Support-exchange
lowering can clear the front-left hold, but not without retiming later
WAVE support. Next: a matched middle-left rate-allocation replay that
shortens horizontal stroke so the slew budget can spend on lift, since
A21/A29 showed that pausing the downward joint alone does not produce
physical clearance.

Evidence is in
`/home/volly/pico/hexapod-evidence/wave-matched-receiver-transfer-20261109-01`.

## Batch A31 — matched middle-left stroke shorten (2026-11-09)

`HEXAPOD_MATCHED_STROKE_SHORTEN=middle-left` re-resolved the middle-left
swing plan once at the recorded miss open (absolute 37.007 s / scorecard
36.005 s) with a shorter foothold. First physics change was sequence 7203,
after the rear-left and front-left miss windows, so the matched identity
prefix held.

| Trial | Step scale / lift | Middle-left peak | Clearance | Route |
| --- | ---: | ---: | ---: | --- |
| A19 reference | — | 0.01 mm | 37/40 | Passed |
| Stroke ×0.55 | step 17 mm | 0.02 mm | 36/40 | Passed; new right-middle loaded hold |
| Stroke ×0.30 and lift ×1.60 | step 9 mm | 0.05 mm | 34/39 | Passed; two later right-middle misses |

Physical middle-left clearance stayed far below 1 mm. Path edits in the
miss window do not overcome the A21 observation that the recorded body
pose leaves this foot without a free-joint clearance solution under the
ordinary landing family. The stroke-shorten code was removed.

A matched commanded body-height bump
(`HEXAPOD_MATCHED_BODY_HEAVE=middle-left`, absolute 36.900–37.247 s) was
tried next:

| Heave | Middle-left peak | Clearance | Notes |
| --- | ---: | ---: | --- |
| +5 mm | 0.04 mm | 37/40 | Prefix after 35.9 s only; no new misses |
| +15 mm | 0.03 mm | 34/40 | New right-middle and later front-left misses |

Chassis raise in the window is not enough to produce physical middle-left
clearance either. The heave code was removed after the score.

Evidence is in
`/home/volly/pico/hexapod-evidence/wave-matched-stroke-shorten-20261109-01`
and
`/home/volly/pico/hexapod-evidence/wave-matched-body-heave-20261109-01`.

## Batch A32 — matched transfer plus cascade-hold release (2026-11-09)

A30 cleared the front-left hold locally and left two later loaded holds.
`HEXAPOD_MATCHED_TRANSFER_STACK=1` replayed that receiver lower and also
forced those cascade feet out of support-hold (right-middle near 36.74 s,
front-right near 38.53 s) with a matching lift-priority gate relaxation.

The stacked run cleared the original front-left miss to 1.15 mm, then
stopped during reverse WAVE after the right-middle release (exit 1 at
about 38 s, 7627 physics steps). Lead counts were 14 transfer lowers and
43 cascade releases. Releasing the post-transfer holds is not a safe
patch for the A20/A30 drag shift.

All matched stack code was removed. The retained complete-route baseline
remains the A19 five-flag opt-in set at 37/40 cleared swings. Matched
support-exchange clears the front-left locally; matched middle-left path,
heave, and tibia-pause edits do not produce physical clearance; patching
the transfer cascade by releasing holds aborts the route.

Evidence is in
`/home/volly/pico/hexapod-evidence/wave-matched-transfer-stack-20261109-01`.

## Batch A33 — ascent-response compensator (2026-11-09)

Frozen A19 baseline. Server-only screen
`HEXAPOD_MATCHED_ASCENT_RESPONSE=rear-left` (and the whole-route twin
`HEXAPOD_NATIVE_WAVE_ASCENT_RESPONSE_SCREEN`) rebuilt a lift-favoring IK
step when issued toe height led measured height by ≥2 mm under slew
saturation, capped at the planned Cartesian swing height (no lead above
plan). Insertion was after A19 lift-priority with re-slew.

Matched rear-left probe (absolute 32.467–32.667 s): six interventions,
first physics change sequence 6309, local rear-left middle-half peak
about 1.13 mm. The 60 s scenario stopped during reverse WAVE (exit 1,
7652 physics steps) with clearance 32/36 before the stop. Same failure
class as matched ascent lead (A28): early RL command reshaping clears
that swing and retimes later support.

Code removed after the score. Whole-route enable was not attempted.
Next: A34 receiver-contact-gated lift permission for the front-left
hold, without raising the 14 mm receiving-support cap.

Evidence is in
`/home/volly/pico/hexapod-evidence/wave-ascent-response-20261109-01`.

## Batch A34 — receiver-contact-gated lift (2026-11-09)

Frozen A19 baseline. Server-only
`HEXAPOD_NATIVE_WAVE_RECEIVER_CONTACT_GATE=1` held WAVE liftoff while a
scheduled receiver was airborne, without raising the 14 mm receiving-support
cap.

| Trial | Gate | Result |
| --- | --- | --- |
| Any other planned-stance foot airborne | 338 holds | Exit 1 at ~33 s; clearance 4/13 before stop |
| Contralateral same-row pair only (FR↔FL, …) | 40 holds | Completed 60 s; first physics change sequence 7633 (after the three A19 residual windows); FL still 0.29 mm; clearance 36/40 with a new right-middle miss |

The broad gate over-holds. The pair gate preserves the A19 residual prefix and
does not touch the front-left exchange: that miss is a mid-swing loaded hold
after liftoff was already allowed, not a liftoff blocked by an unplanted pair
receiver. Extra Z lowering remains the only local FL clear (A20/A30), and it
still fails whole-route retention.

Code removed. Retained complete-route baseline remains the A19 five-flag stack
at 37/40.

Evidence is in
`/home/volly/pico/hexapod-evidence/wave-receiver-contact-gate-20261109-01`.

## Frozen baseline — A19 (2026-11-09)

**WAVE clearance work on the long-walk scorecard is frozen.** The retained
complete-route result is the A19 five-flag opt-in stack:

```bash
HEXAPOD_NATIVE_WAVE_INTERLEAVE_SCREEN=1
HEXAPOD_NATIVE_RIPPLE_INTERLEAVE_SCREEN=1
HEXAPOD_NATIVE_DELAYED_SWING_SCREEN=1
HEXAPOD_NATIVE_WAVE_RECEIVING_SUPPORT_SCREEN=1
HEXAPOD_NATIVE_WAVE_LIFT_PRIORITY_SCREEN=1
```

Scored on `hexapod-server/scenarios/05_long_walk_feasible_health.toml` (absolute
path from repo root): **37/40** middle-half swings clear >1 mm, all six
collection segments >70%, full 60 s completes. Three known reverse-WAVE
residuals remain open issues, not merge blockers for this freeze:

| Residual | Peak | Mechanism (A19–A34) |
| --- | ---: | --- |
| Rear-left | 0.59 mm | Issued ascent already high; plant tracks slowly. Command reshaping clears locally and retimes the route (A28/A33). |
| Front-left | 0.29 mm | Receiver airborne after full 14 mm receiving-support; mid-swing loaded hold. Extra receiver Z clears locally and shifts drag (A20/A30). Liftoff-pair gates do not hit this exchange (A34). |
| Middle-left | 0.01 mm | Rate fight + contact/pose lock. Path, pause, stroke, and heave edits do not produce physical clearance (A21/A29/A31). |

**Do not** resume single-swing matched patches, ascent leads, extra receiver Z
beyond 14 mm, cascade-hold releases, or broad airborne-stance hold gates as
WAVE clearance levers. Physics-sim / motor constants stay fixed for this track
(campaign E is separate).

Regression guard for later work: with the five flags set and no new screens,
replay must keep **≥37/40**, collection gates, and route completion. Prefer
bit-identical 12,000 foot records when claiming no WAVE change.

## Body height and pitch at the front-left miss (2026-11-09)

The three A19 residuals are not one clearance bug.

| Residual | What the command is doing | What is scarce |
| --- | --- | --- |
| Rear-left, middle-left | Swing target is already above the floor. The joint step does not get the toe there. | Slew shared between femur and tibia |
| Front-left | Front-right receiver has used the full 14 mm lower and is still short. Front-left stays in contact and holds the chassis. | A walk-time command that can lower a body that is already above its setpoint |

Replay is the A19 five-flag run
`batch-c-swing-transfer-20261109/ascent/off` (ascent, membership, placement,
unload-hold, and receiver-XY screens unset). Score time is
`(time_us - 1_002_000) / 1e6`.

Across reverse WAVE (30–39 s), on every body sample:

- Measured height sits **11–23 mm above** the 140 mm effective height (mean 17.5 mm). Peak on the whole 60 s run is 23.3 mm high; other segments do sag, down to 24 mm low.
- `height_hold_m` is **0** for the whole segment. The hold elsewhere on the run does prop a sag (up to +13 mm).
- Pitch error `measured − pose` stays nose-up, **+0.012 to +0.163 rad** (mean +0.091). The pose itself is nose-down, about −0.07 rad.

At the front-left exchange:

| t (s) | Body above 140 mm | Measured / pose pitch | Front-right | Front-left |
| ---: | ---: | --- | --- | --- |
| 34.90 | 16.3 mm | +0.044 / −0.068 rad | Airborne, lower = −14.0 mm, emitted still 2.9 mm above its last contact | In contact, emitted 4.7 mm below its last contact |
| 35.10 | 17.7 mm | +0.056 / −0.075 rad | Still airborne at the −14 mm cap, 5.7 mm above its last contact | Swing has started, contact still true |

Front-right contact is back by 35.31 s, with the emitted height on the remembered contact. Through reverse WAVE the front-right receiver is saturated and airborne for 98 ticks. On those ticks the body is 17 mm high on average and the emitted foot is still 6.1 mm above the remembered contact (max 14.5 mm).

Two existing down-paths are silent here:

- `bodyHeightHoldOffsetM` returns 0 during a walk when measured height is above the command. The integral fast-decays in that case. A capped pull-down (20 mm) exists for STAND only. The comment on that branch records why a general walk pull-down was refused: it deepens cyclic support dips. The same file notes 27–40 mm of heave against drag.
- Height-policy tilt squat is `0.12 * max(0, |RP| − 0.08)` and uses **measured** roll/pitch, not the error against the pose. At 34.90–35.10 s measured pitch is 0.044–0.056 rad, under that threshold, so the request is 0. Walk tilt feedback is a separate term and is already adding nose-down: gain 0.24 on `(measured − pose)`, clamped to ±0.24 rad. The pose at 35.10 s is −0.075 rad and the body is still nose-up.

A31's matched body heave raised the chassis in the middle-left window. That is the other direction, and it did not clear the middle-left. A20/A30 lowered the front-right past 14 mm, cleared the front-left locally, and left a later loaded swing. Receiver XY stepped the saturated foot toward its old contact and added a miss. None of those give the chassis a way down while leaving the 14 mm cap alone.

`HEXAPOD_WAVE_RECEIVER_SQUAT_SCREEN` is default-off. It runs only for native WAVE with the delayed-swing and receiving-support screens already on. The amount is `min(overshoot, remaining gap)`, rate-limited at 0.4 m/s and capped at 20 mm, and it does not raise the 14 mm lower. The first form shortened every contacting foot except the saturated receiver, and let that offset fade across later WAVE ticks. Tests for the hold, the tilt sign, the tilt-squat threshold, and the squat bound are in `test_body_controller_height_hold.cpp` and `test_locomotion_feasibility.cpp`.

Scored on the same route with the five flags set and every other new screen unset
(`batch-c-swing-transfer-20261109/receiver-squat`). Off reproduced A19:
37/40, front-left peak 0.29 mm at 3.38 N, route complete. On, the front-left
window itself cleared (peak 3.89 mm, load 1.31 N, hold 0, front-right contact
at 35.04 s instead of 35.185 s). The squat also ran on the other saturated
receiver ticks in reverse WAVE. The route then stopped in the next segment
(exit 1, 7878 physics steps). Cleared count was 36/41, with new sub-millimetre
swings on the rear-right, middle-right, middle-left, and a later front-left,
plus a front-right swing at 0.22 mm and 2.04 N. Reverse-WAVE peak speed rose
from 0.183 m/s to 0.231 m/s. Do not keep.

The same screen was then limited to one case: exactly one saturated receiver, and only its contralateral partner, and only while that partner is in contact and commanded at least 1 mm below its own last contact. Other stance feet are left alone, and the squat clears on the tick that condition ends. Scored in `batch-c-swing-transfer-20261109/receiver-squat-partner`. The route completed. The original front-left window rose to 5.18 mm and 1.26 N, with the hold cut from 110 ms to 20 ms, and the front-right touched down at 35.035 s. A later front-left swing then stayed at 0.0 mm under 4.16 N for 120 ms, and the rear-right added a 0.03 mm swing at 0.98 N. Cleared count was 34/39. Reverse-WAVE collection rose to 87.33% and the speed peak stayed at 0.183 m/s. Do not keep. The screen stays default-off, and the five-flag stack remains the baseline.

A slow stance bleed was scored next, `HEXAPOD_WAVE_BODY_OVERSHOOT_SCREEN`. While native WAVE overshoot exceeds 10 mm it lowers effective stance height at 5 mm/s, capped at 20 mm, and releases at that rate after WAVE. The unit bound is in `test_body_controller_height_hold.cpp`. On the A19 route (`batch-c-swing-transfer-20261109/body-overshoot`) the run completed. Cleared swings stayed 37, now out of 39. The rear-left and the 35.0 s front-left left the miss list, and the front-right was in contact at 35.035 s. The front-left load returned at 36.6 s: −0.11 mm, 4.81 N, held 105 ms. The middle-left was 0.16 mm at 0.56 N. Reverse-WAVE collection rose to 87.93% and the speed peak moved from 0.183 m/s to 0.191 m/s. Bringing the stance down across the segment moves the same loaded swing later and makes it heavier. Do not keep. No further foot-height or one-rate body-height screen is warranted on this route. The five-flag stack remains the baseline.

## What holds the body up (2026-11-09)

Measured on the frozen five-flag run `body-overshoot/off`, not on a new screen. Score time is `(sequence_id - 2) * 5 ms`. Normal impulse is the physics trace. Sim +Z is forward (front spheres sit about 0.74 m ahead of the rear pair). Robot weight from the dynamics constants is 14.99 N.

The mean normal force stays at **1.00 × weight** from 18 s through 41 s. The body is not thrown upward. It is standing in a higher equilibrium.

| Score time | Segment | Height above 140 mm | Measured / pose pitch | Rear / mid / front load | Load centroid vs feet |
| --- | --- | ---: | --- | --- | ---: |
| 18–20 s | Tripod, 0.10 m/s, heading π/2 | 5 mm | ~0 / 0 | even, about 33% each | 0 mm |
| 21–29 s | Ripple, 0.07 m/s, heading π/2, yaw 0.35 | 9–12 mm | +0.01 / ~0 | rear and front ~36%, middle ~26% | 4–10 mm **aft** |
| 30–38 s | Reverse WAVE, 0.05 m/s, heading π, yaw −0.30 | 16–19 mm | +0.02 to +0.04 / **−0.06 to −0.07** | rear falls to 12–29%, middle up to 60% | 17–31 mm **forward** |
| 40–41 s | Tripod after WAVE | 12–15 mm | ~0 / ~0 | even again | back to 0 mm |

At 30 s the pose pitch steps from about 0 to −0.063 rad in the same second the height steps from 10.5 mm to 19 mm and the load centroid crosses from behind the feet to in front of them. The height hold is already 0 before that step. Walk tilt feedback then adds more nose-down, because measured pitch is above the pose. The command and the chassis have opposite signs for the whole reverse-WAVE segment.

That is the source of the extra height. `body_rotation` is the transpose of `rotY(pitch)`. At pitch −0.065 rad a forward foot (`x > 0`) gets `Δz ≈ −0.065 x`, so the front targets move down and the rear targets move up. On a unilateral ground that loads the front and middle, unloads the rear, and the chassis settles nose-up and higher. Net force never exceeds weight. Tilt feedback then adds more of the same nose-down command. Taking the height back out with a squat or a bleed plants the current receiver and hands the same load to the next swing.

## Open investigations

Closed, do not reopen:

- Foot clearance patches, extra receiver Z, receiver XY, membership, placement, and unload-hold as a fix for the front-left hold.
- A squat of contacting feet, a squat of only the propping partner, and a 5 mm/s stance bleed. All three move the loaded swing. The screens stay default-off.
- “Something pushes the body up.” The normal force matches the weight.

Still open, in this order:

1. **Lean sign flip, scored, do not keep.** Negative pose pitch does lower the front foot targets (`body_rotation` = `rotY(pitch)` transposed). `HEXAPOD_WAVE_REVERSE_LEAN_SIGN_SCREEN` negates that vx pitch term on native WAVE when `vx < 0`. On the five-flag route the command during 30–39 s went from pose −0.067 / measured +0.024 to pose +0.043 / measured +0.092. Mean height fell only from 17.5 mm to 14.4 mm above 140 mm. The route finished, cleared swings were 32/38, and the front-right carried 5.78 N. The body moved with the new command instead of settling back to 140 mm. Screen stays default-off.
2. **Leg length, measured, not a tracking miss.** On the five-flag run through 30–39 s the body origin is at 157 mm and the stance command places contacting feet 141–145 mm below that origin. Forward kinematics of the measured joints matches that command within a few millimetres on the front and middle (middle-right vertical gap 0.0 mm, front-right +1.3 mm). Coxa distance stays inside about 7 mm. The legs are at the commanded length. That length still reaches the ground while the body is at 157 mm, because the foot target is a body-frame offset, not a world height of 140 mm. The height hold is the term that would shorten the offset, and it stays at 0. Airborne feet do hang 4–8 mm below the command; that is the separate ascent-rate residual. Trace fields `measured_foot_body_m` and the two coxa distances are on the existing foothold trace.
3. **Servo lag, measured, and taken as the planning budget.** Airborne mid-swing feet are 25–42 mm below the Cartesian command and have mostly caught up by descent. The issued joint step stays under the 7.48 rad/s slew cap. The angle trails that command by 0.10–0.20 rad. There is no separate seek-time table: ramp lag is 80 ms from `2ζ/ωn`, and a 2% step would be about 0.23 s, unverified by a step log. Halving the shared phase while an early-swing foot is under 10 mm (`HEXAPOD_WAVE_MEASURED_LIFT_CLOCK`) shrank the mid-swing gap only to about 23–26 mm and dropped clearance to 24/27, with a 4.53 N middle-right hold. Do not keep. Do not raise `ωn`. A blanket 80 ms ascent lead (A25) already aborted the route. See “Servo tracking on airborne swings.” This does not remove the high body.
4. **The ripple step at 21 s.** Height goes from 5 mm to about 11 mm and the hold drops to 0 while the load is still aft. Smaller than the reverse-WAVE step, and not explained by the lean.

## Clearance campaign closed (2026-11-09)

The five-flag stack is the retained result: **37/40** on
`05_long_walk_feasible_health.toml`, route complete, every collection segment
above 70%. Every screen added after that stays default-off.

The high body is not a tracking miss. Through reverse WAVE the body origin is
at 157 mm and contacting feet are commanded, and measured, about 141 mm below
it. That body-frame offset still reaches the ground, so the stance command
never shortens the legs. The walk height hold is the term that would, and it
returns 0 while the body is above the command. Shortening the legs anyway
(squat or 5 mm/s bleed) moves the loaded swing. Reversing the backward pitch
lean makes the nose higher and drops clearance to 32/38.

Do not add another height or lean screen on this route.

The leftover fault is smaller and separate. Airborne feet hang below their
swing command. That is a servo-tracking question. It does not remove the high
body, and the ascent-rate screen that chased it failed the 37/40 gate.

## Servo tracking on airborne swings (2026-11-09)

On the same five-flag run, mid-swing measured feet sit well below the
Cartesian command. Positive means the measured foot has not risen yet.
Window is reverse WAVE, 30–39 s.

| Leg | Ascent mean | Mid-swing mean | Descent mean |
| --- | ---: | ---: | ---: |
| Rear-right | 34 mm | 33 mm | −3 mm |
| Rear-left | 30 mm | 42 mm | −2 mm |
| Middle-right | 5 mm | 33 mm | 5 mm |
| Middle-left | 15 mm | 25 mm | −5 mm |
| Front-right | 11 mm | 35 mm | 10 mm |
| Front-left | 9 mm | 27 mm | 1 mm |

Most legs have caught the command by descent. The hole is a lag, not a fixed bias.

`HEXAPOD_SERVO_TRACK_TRACE=1` logs the issued joint command against the
measured angle. Through that window the command step averages 9–20 mrad per
5 ms tick. The WSL profile caps the issued step at 20 mrad (`4 rad/s`) before
any optional walking slew reduction. The simulated motor has a separate
`7.48 rad/s` no-load speed. The measured angle trails the issued command by
about 0.10–0.20 rad on the femur and tibia (peaks 0.3–0.5 rad). Compare requested
and issued targets to quantify slew loss, and issued and measured targets to
quantify tracking error. The miss-specific samples below report both.

There is no separate measured seek-time table. The times below are the model,
plus the walk that model just produced.

| Quantity | Value | Source |
| --- | ---: | --- |
| No-load seek | 0.14 s per 60° (7.48 rad/s) | MG996R datasheet, `kServoNoLoadSpeedRadPerSec` |
| Ramp lag | `2ζ/ωn` = 80 ms | Critically damped loop at 25 rad/s. Used as the A25 lead |
| Step to 2% | about 0.23 s (`5.8/ωn`) | Same model. Not confirmed by a sim step-response log |
| Reverse-WAVE joint trail | 0.10–0.20 rad at 2–4 rad/s | `HEXAPOD_SERVO_TRACK_TRACE` on the five-flag run, 30–39 s |
| Reverse-WAVE foot trail | 25–42 mm at mid-swing, mostly gone by descent | Same run, commanded versus FK |

An older sequential census on this plant saw a larger hole, 41–79 mm, while the
command was pinned at no-load speed for 22–35% of samples
(`docs/SEQUENTIAL_WALK_DISTANCE_LEFTOVERS.md` §3.15). Current WAVE is the milder
case: the slew cap is not binding.

Plan the swing inside what this sim delivers. Do not raise `ωn` to hide the
lag, and do not wait on a bench comparison before planning. The budget is a
foot that is about 30 mm and about 80 ms late at mid-swing and back on the
command before touchdown. Leading every yawed WAVE ascent by that 80 ms (A25)
cleared the rear-left locally and then aborted the route at the velocity
limit, so a blanket earlier command is not the plan.

`HEXAPOD_FOOT_HEIGHT_ATTRIBUTION_TRACE=1` records the same tick's Cartesian
foot Z, the forward kinematics of the issued joint command, and the forward
kinematics of the measured joints. It does not change behavior. Mid-swing
means of reverse WAVE, 30–39 s, in millimetres. Positive hole means the
measured foot is below the Cartesian target. Plan is Cartesian minus issued
FK. Plant is issued FK minus measured FK. The femur and tibia columns are the
sum of this tick's height contribution over the window, not a position.

| Leg | Samples | Hole | Plan | Plant | Femur sum | Tibia sum |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Rear-right | 109 | 26.1 | 11.2 | 14.9 | 196.7 | −59.0 |
| Rear-left | 101 | 39.7 | 15.7 | 24.0 | 179.7 | −30.4 |
| Middle-right | 101 | 24.4 | 12.9 | 11.5 | 173.9 | −69.8 |
| Middle-left | 124 | 24.0 | 6.5 | 17.4 | 242.9 | −83.1 |
| Front-right | 110 | 34.0 | 21.9 | 12.1 | 77.0 | 25.2 |
| Front-left | 140 | 18.9 | 6.4 | 12.5 | 201.7 | −53.9 |

Both slices are real. The rear-left hole is mostly the plant (24 of 40 mm). The
front-right hole is mostly the command that never got issued (22 of 34 mm).
On five of the six legs the tibia steps over the window lower the toe while
the femur steps raise it. The physics-sphere comparison is not in this trace.
The kinematic foot and the collision sphere remain a separate join.

The same trace with `z_ik_m` added splits that unissued lift. Pre-slew forward
kinematics matches the Cartesian Z on every leg (inverse-kinematics column
0.0 mm). The whole plan slice is the slew clamp: front-right 21.9 mm, rear-left
15.7 mm, middle-left 6.5 mm. The Cartesian target fits the leg. The rate limit
is what drops the foot before the servo sees it.

`HEXAPOD_WAVE_SELECTIVE_JOINT_SPLIT=1` redirects a toe-down femur or tibia step
only when the plant gap is larger than that slew gap. No phase hold and no
horizontal slowdown. On the five-flag route it stopped in the segment after
reverse WAVE (exit 1, 7867 physics steps). Cleared swings were 31/41. The
rear-left and middle-left stayed on the miss list, and new loaded swings
appeared on the middle-right (6.83 N), front-right (6.69 N), and a later
front-left (5.74 N). Do not keep. The screen stays default-off.

`HEXAPOD_WAVE_UNIFORM_LEG_SLEW=1` then scales every joint of a swinging leg by the same factor, so a clipped step stays on the ray from the previous command to the inverse-kinematics target. Stance legs keep the independent clamp. On the five-flag route it stopped during reverse WAVE. Cleared swings were 16/45, middle-half contact rose to 529/864, and several feet stayed loaded, including the front-left at 5.62 N and the front-right at 5.36 N. Do not keep. Preserving the IK foot direction does not survive the route. The clearance line stops here. The five-flag stack remains the baseline.

`HEXAPOD_WAVE_MEASURED_LIFT_CLOCK=1` slows the shared phase by half while any
native-WAVE foot with swing τ under 0.40 is still under 10 mm of measured
clearance, for at most 150 ms, and does not repay the missed phase. On the
five-flag route the clock off reproduced 37/40. Clock on finished the route.
Mid-swing gaps fell (rear-left 42 mm to 24 mm, front-right 35 mm to 26 mm)
but stayed above 20 mm. Cleared swings were 24/27. A middle-right swing sat
at 0.0 mm under 4.53 N. Reverse-WAVE peak rose from 0.183 m/s to 0.227 m/s.
Do not keep. The screen stays default-off.

## Split causes — closed for patching (2026-11-10)

`HEXAPOD_FOOT_HEIGHT_ATTRIBUTION_TRACE` on the five-flag run, reverse WAVE,
mid-swing. The inverse-kinematics foot matches the Cartesian height on every
leg (0.0 mm). What happens after that is two different slices:

| Leg | Hole | Slew clamp | Servo behind the issued command |
| --- | ---: | ---: | ---: |
| Rear-left | 39.7 mm | 15.7 mm | 24.0 mm |
| Front-right | 34.0 mm | 21.9 mm | 12.1 mm |
| Middle-left | 24.0 mm | 6.5 mm | 17.4 mm |

The front-right hole is mostly the per-joint slew clamp discarding a solution
that already fit. The rear-left and middle-left holes are mostly the 25 rad/s
servo still behind the command that was sent. On five of the six legs the
tibia steps over the window lower the toe while the femur steps raise it.
The loaded front-left is not this hole in the leg-wide average. That foot is
holding a body origin at 157 mm, and the stance command of about 141 mm below
that origin still reaches the ground. Those averages are not the account of
the three scored misses. The aligned samples are in
`docs/LOCOMOTION_PIPELINE_REDESIGN.md`: the rear-left cleared swing loses
more height to slew than the miss, the middle-left miss is 28.5 mm of slew
with the measured foot above the issued command, and the front-left pre-IK Cartesian target
projects to 12.8 mm of clearance at the scored tick. Diagnostics on
this evidence are complete. The five-flag baseline stays.

Scored repairs of the slew slice do not keep the route. Uniform scaling of a
swinging leg’s whole step stopped the walk at 16/45. A global toe-down
refusal cleared the rear-left and middle-left and fell to 35/37. The same
refusal only when the servo gap was the larger slice stopped the walk at
31/41. Do not edit `clampJointTargetsToServoDynamics` again as a clearance
patch. Do not retune `ωn`.

A future execution change should model the outgoing and receiving legs as
one handoff. The current tests leave shared phase changes and joint clamps
as separate, scored experiments. The five-flag stack at 37/40 remains the
reference for any handoff or trajectory candidate.

## Bounded handoff and physical swing paths (2026-11-11)

The rebuilt five-flag route reproduced all three misses. Front-left's
stability hold expires at phase 0.892, past `duty + 0.07 = 0.89`, even
though the exclusion margin is −11.1 mm. At 35.140 s the outgoing foot
carries 5.75 N and the scheduled front-right receiver is airborne with the
full 14 mm lowering correction. The original receiver contacts the plane
at 35.185 s. By 35.200 s it carries 2.59 N and front-left is down to 1.94 N.

| 60 s route variant | Completion | Reverse-WAVE clearance | Middle-half contact | Reverse collection |
| --- | --- | --- | --- | --- |
| Five-flag reference | Complete | 37/40 | 153/921 | 80.51% |
| Extend any continuously held lift until it is safe, or skip at 65% of swing | Stop at 38.850 s | 31/42 | 263/910 | 86.17% of the observed segment |
| Extend only at expiry with the opposite scheduled receiver airborne | Stop at 39.125 s | 30/44 | 270/934 | 77.99% |
| Same paired extension with a ramp toward 65% planar body demand | Complete | 35/42 | 212/932 | 86.39% |
| Rear-left replay from actual release, rejoined before touchdown | Complete | 35/40 | 155/918 | 84.45% |

Both paired extensions skipped two front-left swings, included in the
denominators. Front-right contact in the target handoff moved to 35.235 s
with the hold alone and to 35.215 s with reduced demand. Continued holding
kept the outgoing foot loaded and made the receiving foot later. The
demand reduction recovered route completion with additional dragging.
After removing the trial controller changes, the restored 60 s route
completed at 37/40 and matched all 12,000 reference foot-physics records.
The rebuilt swing trajectory, link-rate governor, feasibility, and
pose/stability tests all passed.

The offline path screen starts from the previous issued wire target.
It bounds each 5 ms step to 20 mrad, rejoins the reference command before
touchdown and scores the physical sphere and normal impulses. On the
rear-left capture, the reference replay differs from the original route
by 0.185 mm at peak and at most 1.89 mm in swing XY. The selected path
clears 1.90 mm with 0.61 mm touchdown-position difference at the reference
landing sample and a 5 ms contact delay in that replay. With all 25 commands
issued through the live controller and its existing guards, the named
swing reaches 2.77 mm, up from 0.59 mm. Later exchanges bring the total from three
misses to five.

The middle-left reference replay reproduces the 0.012 mm peak. The best
of 118 paths starting at swing reaches 0.14 mm. Starting 35 ms earlier
raises the best of 106 paths to 0.19 mm. The physical foot stays lightly
loaded while its femur and tibia targets spend much of the ascent on
opposing 4 rad/s command limits. The results bound this family of paths
and motivate testing unloading and stance-exit geometry before changing
swing timing again.

Raw traces, cutpoints, experiment source diffs and scores are in
`/home/volly/pico/hexapod-evidence/wave-handoff-20261111.oqiTjH`.

## Receiver contact before the liftoff guard expires (2026-11-11)

Front-right was scheduled to support well before the 35.030 s front-left
swing. It briefly carried at least 1 N at 34.810, 34.870 and 34.890 s,
for one 5 ms sample each, then lost load. It stayed below 1 N until 35.185 s.
This distinguishes contact retention from the first touchdown.

The short physics replay begins at the live 34.895 s bus sample. Aligning
all six sphere trajectories to the full route gives less than 0.001 mm
of XY error through the original swing. Among 72 fixed-command waveforms,
five paired offsets put at least 1 N on front-right for four consecutive
ticks before the original guard expired. Each tested single-foot family
had zero. The live controller can authorize the outgoing swing earlier
as the support state changes, so the closed-loop route scores that effect.

Matched live offsets start at 34.920 s and ramp to a 3 mm front-right
lower and 2 mm front-left raise while the feet use stance kinematics.
The receiver-only control applies just the front-right offset. All runs
use the ordinary reach and joint slew limits.

| Trial | Front-left release | Front-left clearance / mean load | Full-route result |
| --- | ---: | ---: | --- |
| Five-flag reference | 35.140 s | 0.29 mm / 3.38 N | Complete, 37/40 |
| Paired, fade through 35.140 s | 35.030 s | 7.43 mm / 0.62 N | Stop at 36.690 s |
| Paired, fade through 35.200 s | 35.030 s | 9.11 mm / 0.63 N | Stop at 38.150 s |
| Receiver only, short fade | 35.030 s | 4.03 mm / 1.16 N | Stop at 38.180 s |
| Short pair with 60 ms fused-contact dwell | 35.030 s | 7.43 mm / 0.62 N | Same 7,339 physics records as short pair |
| Short pair with 125 ms fused-contact dwell | 35.065 s | 3.87 mm / 1.42 N | Complete, 34/39 |

The 60 ms dwell had already elapsed by the scheduled release. Fusion
reported confirmed stance by 34.940 s in the short-pair run, while the
first four consecutive physical samples above 1 N start at 35.035 s.
Confirmed contact and a sustained load transfer are distinct observations.
The 125 ms dwell moved the release by 35 ms and recovered completion,
with a later front-left swing carrying 3.26 N and clearing 0.02 mm.

Use `HEXAPOD_FOOT_PHYSICS_TRACE=2` for signed per-leg horizontal friction
impulses in simulation X/Z, chassis position and twist in the simulation
frame, and solver status on the same record. Setting `1` retains the
clearance trace fields. The trace is diagnostic and does not extend the wire
protocol. With the extra fields removed, the enriched reference matched
all 12,000 ordinary records and the short-pair run matched all 7,339.

The short-pair speed excursion starts on the next front-left touchdown.
Between 36.605 and 36.685 s, planar chassis speed rises from 0.003 to
0.251 m/s. Front-left contributes +0.400 N·s projected along the chassis
velocity change, followed by +0.135 N·s from front-right. Other feet
partly oppose it. The reference front-left is unloaded over the same
window. The modified front-left has a 65–83 mm longitudinal Cartesian
target error around touchdown. The target azimuth is 0.49–0.68 rad
away from measured FK. Those figures describe the pre-slew target.

A matched coxa limit at the following touchdown used the A24 tracking
band of 0.16 rad and the same 4 rad/s command envelope. It left the
first exchange at 7.43 mm. At the following touchdown it reduced the
front-left impulse over the original speed-excursion window from +0.400
to +0.162 N·s and the peak from 0.251 to 0.068 m/s. The route still stopped
at 37.900 s. The same foot contributed +0.377 N·s over the 65 ms leading
to the new speed excursion. The second repeat points to managing the
loaded foot's horizontal tracking through each landing and ensuing stance.

All trial controller code was removed. The 37/40 controller and its
guard thresholds remain the scored reference. The next candidate should
identify a large final horizontal target error combined with verified
receiving support, then limit the resulting stance impulse through at
least two handoffs. Use the existing swing and stance planners, and
evaluate sustained support and actual joint tracking separately. Check
for the same impulse moving to a different leg or a later swing.

Evidence, scripts, and experiment patches are in
`/home/volly/pico/hexapod-evidence/wave-receiver-retention-20261111.Z6g3Gz`.

## Touchdown-to-stance reference test (2026-11-11)

The [redesign proposal](LOCOMOTION_PIPELINE_REDESIGN.md#a-shared-landing-reference-for-swing-and-stance-2026-11-11)
gives the gait schedule, achieved support and final issued target separate
owners. The simulation prototype qualifies a leg after 40 ms of observed
no contact during swing. On descending contact with a large horizontal
tracking error it bounds the Cartesian target around measured FK and
carries the bounded reference into stance. The radius is one motor time
constant of configured coxa travel projected to the foot. The prototype
arms above twice that radius and leaves the vertical and slew paths in
place. The approach variant may arm within 8 mm of remembered ground
before contact.

| Trial | Full route | Reverse clearance | Middle-half contact | Reverse collection |
| --- | --- | ---: | ---: | ---: |
| Ordinary five-flag reference | Complete | 37/40 | 153/921 | 80.51% |
| Early transfer only | Stop at 36.690 s | 26/30 observed | 110/673 | 77.43% of the observed segment |
| Early transfer + contact handoff | Complete | 33/40 | 161/924 | 84.95% |
| Early transfer + approach handoff | Stop at 40.120 s | 31/39 | 183/903 | 90.90% |
| Ordinary + contact handoff | Complete | 34/39 | 146/927 | 87.52% |
| Ordinary + approach handoff | Complete | 18/42 | 483/923 | 62.19% |
| Ordinary + one-shot landing anchor | Complete | 36/39 | 121/920 | 85.05% |
| Early transfer + one-shot landing anchor | Complete | 34/40 | 147/921 | 84.48% |
| Ordinary + landing anchor with geometric lift evidence | Complete | 37/40 | 153/921 | 81.04% |
| Early transfer + landing anchor with geometric lift evidence | Complete | 34/40 | 147/921 | 84.48% |

The matched contact run preserves the early-transfer physics prefix
through 36.580 s. The front-left handoff arms at 36.585 s with 57.5 mm
of horizontal target error. Over the previous failure window, front-left
impulse projected along the original chassis velocity change falls from
+0.400 to +0.137 N·s and peak speed from 0.251 to 0.048 m/s. The route
also passes the later 37.9 s window and completes. Enabling the same
contact handoff from WAVE entry reproduces all 12,000 records of the
matched contact run. The earlier clearance misses need a liftoff or
swing-path intervention.

The ordinary route first arms on middle-left at 36.250 s, immediately
after its 0.012 mm physical swing. It also arms on later swings below
1 mm. A spell with the contact flag clear is insufficient evidence
of a real lift. The approach variant also arms on marginal swings
before contact and greatly increases drag.

The one-shot anchor captures measured horizontal contact in the world
frame, preserves it to stance entry, and seeds the existing stance
integrator at that point. It ramps the stance stroke over 80 ms and
then resumes the ordinary stance velocity. It retains the 4 rad/s limit.
On the matched route, it lowers the original speed peak to 0.046 m/s
and front-left impulse to +0.083 N·s. On the ordinary route it activates
once. There are still three clearance misses and one fewer scheduled
swing, with fewer loaded mid-swing samples.

Requiring at least 1 mm of estimated clearance over the remembered
contact height during the preceding swing excludes the ordinary
middle-left false landing at 36.250 s. The ordinary route arms once
near WAVE exit and preserves all 40 swing opportunities and 37 clears.
In the early-transfer case, front-left has a 3.55 mm estimated flight
peak and still arms at 36.585 s. The route completes with 34/40 and
preserves the impulse reduction. The remaining low-clearance swings
include feet that never qualified for the handoff.

The retained simulation opt-in is
`HEXAPOD_NATIVE_WAVE_LANDING_ANCHOR_SCREEN=1`. It requires simulated
joint positions and a valid native WAVE body pose. The matched
receiver perturbation, fixed replay window and alternative clamps
are kept only in the evidence directory. The 1 mm geometric witness
uses estimator and FK data. Ground-truth sphere and impulse data
are used by the scorer. Hardware contact and command echo are outside
this experiment's authorization.

The retained version preserves body Z when projecting the horizontal
anchor. If the reach clamp needs to change Z, it leaves that sample's
target in place. The rebuilt opt-out matched all 12,000 reference
physics records. Opt-in completed the ordinary route at 37/40 with
153/921 mid-swing contact samples and 80.49% reverse collection. With
the receiver perturbation restored for testing, it matched all 12,000
records of the qualified prototype and retained the 0.046 m/s peak in
the original failure window. The receiver perturbation was removed
from the final server build. Five focused CTests passed, including the
anchor projection test at nonzero roll, pitch and yaw.

Evidence and experiment patches are in
`/home/volly/pico/hexapod-evidence/wave-landing-handoff-20261111.PYDx39`.

## Rate-feasible swing execution (2026-11-12)

The native lockstep controller records the most recent non-neutral command
successfully written to the simulator bridge. The planner uses its servo
positions as the start of the command path and the simulated joint positions
and rates for a free-actuator preview. The queued command and measured
position have separate roles. A stale or invalid native cycle clears the
command history and swing candidate.

At an authorized lift, the audit compares the remaining scheduled slot
with the minimum directional joint travel from the issued target through
the nominal lift and landing waypoints. The bound uses simultaneous
motion within a segment and sums the two segment times. For the original
rear-left miss it gives 284 ms in a 242 ms slot. For middle-left it gives
331 ms in a 226 ms slot. This is a lower bound for those waypoints and
does not measure physical foot clearance. The front-left release under
load was outside this planner's support-authorization gate.

The execution test searches lower lift waypoints and touchdown positions
up to 12 mm closer to the preceding foot. Each candidate starts from the
issued joints, fits a smooth rise and descent with the configured
directional rate, and reaches its commanded landing one tick before the
deadline. The free-actuator screen uses the measured initial position and
velocity and the simulated 25 rad/s response. The live plant still checks
ground contact, landing, link speeds and locomotion. Terrain clearance
and foothold nudge remain available on the ordinary planner.

| Trial | Full route | Reverse clearance | Middle-half contact | Reverse collection |
| --- | --- | ---: | ---: | ---: |
| Ordinary reference with landing anchor | Complete | 37/40 | 153/921 | 80.49% |
| Ordinary rate-feasibility audit | Complete, identical 12,000 records | 37/40 | 153/921 | 80.49% |
| Ordinary rate-feasible execution | Complete | 39/40 | 110/914 | 82.77% |
| Early transfer with landing anchor | Complete | 34/40 | 147/921 | 84.48% |
| Early transfer with rate-feasibility audit | Complete, identical 12,000 records | 34/40 | 147/921 | 84.48% |
| Early transfer with rate-feasible execution | Complete | 38/40 | 156/918 | 84.22% |

On the ordinary route the execution variant selected one candidate,
front-left at 31.030 s. The new path shortened its landing by 12 mm.
The highest issued joint rate across the 46 sampled ticks was 3.894 rad/s.
Rear-left and the later front-left miss cleared after the resulting support
sequence changed. Middle-left remained below the 1 mm gate. The perturbed
route improved its clear count but increased total mid-swing contact. It
still had a middle-left miss and a later front-left miss. These results
cover the full route and one controlled contact perturbation.

A separate actuator-preview variant predicted zero clearance at the
original middle-left miss. All nine geometric candidates were reachable,
and zero fit the rate-limited slot. It predicted 30.1 mm of clearance
on the first front-left swing and therefore withheld the candidate
that helped the ordinary route. That variant reproduced the baseline
and was removed from runtime. A shorter velocity ramp and a separate
ground-aligned touchdown check also found no replacement at the
remaining middle-left event. Both replays matched the original
39/40 execution run for all 12,000 samples.

The retained screen also reports the shortest admissible slot for the
candidate family. The shortest slot describes command travel and a
one-tick landing reservation. At the original middle-left miss it is
548 ms against 226 ms available. After the route improves to 39/40,
the later middle-left miss still needs 548 ms from this family against
263 ms available. A small timing adjustment at liftoff
cannot absorb that gap for this candidate family. The preflight should
first test a different stance-exit geometry or a reachable landing
before asking the governor to reserve more time. Contact, actuator
tracking and physical touchdown still require live scoring. Candidate
samples must round-trip through the same IK branch before execution.

`HEXAPOD_NATIVE_WAVE_SWING_FEASIBILITY=1` enables the audit and `=2`
enables the simulation execution screen. Both are default-off and
require the native lockstep path. The execution screen covers the flat
test setup with gravity feedforward and swing terrain corrections out
of the candidate path.

Evidence is in
`/home/volly/pico/hexapod-evidence/wave-swing-feasibility-20261111.JgThMS`.


## Stance-exit preview and moving ground reference (2026-11-12)

The native WAVE feasibility screen now previews stance exit within two
servo time constants of scheduled release. It transports the current
planted target with the commanded twist, reapplies the current stroke
and reach bounds, and uses directional slew from the last issued
command. It also forecasts the nominal waypoint travel time. At swing
entry it compares the predicted joints with the command actually issued
before release. The trace marks a support hold so a delayed release can
be interpreted separately.

On the ordinary execution route, 34 release comparisons had no
intervening hold. Median peak joint error was 0.0062 rad versus
0.0369 rad for holding the old command. Median toe error was 0.94 mm
and the maximum was 2.19 mm. One held release arrived 245 ms after a
79 ms forecast and had 20.83 mm of toe error. This preview can inform
planning while the foot is planted. A held forecast needs revalidation.

For middle-left at 36.035 s the preview came 85 ms before release and
predicted the issued toe within 0.59 mm. Predicted nominal travel was
261 ms in a 240 ms swing. At release the lower bound was 247 ms with
263 ms remaining. The predicted miss of the original time budget and
the actual drag identify different checks. A nominal waypoint bound
below the slot does not guarantee physical clearance.

At release, the issued middle-left toe was 20.26 mm below the observed
ground reference. The offline census searched for a smooth apex by
intersecting the directional joint-rate bounds from the issued pose and
landing, then evaluating the reachable apex in that intersection.
With the original issued pose, even allowing up to 36 mm of landing
retreat did not find a smooth path with 1 mm of predicted clearance in
the frozen body frame. A matched trial eased only the outgoing stance
depth over 80 ms with the existing liftoff eligibility check in place.
The issued toe deficit fell to 6.01 mm and the old candidate family's
minimum slot fell from 548 to 368 ms. Middle-left still dragged. A
second trial kept the eased stance and used a different rate-feasible
apex and ground-aligned touchdown. The frozen-pose preview predicted
10.62 mm. The physical toe reached 0.01 mm in the middle half and the
route subsequently stopped at 39.305 s when native height and velocity
were invalid for the completed-state query.

| Trial | Full route | Reverse clearance | Middle-half contact | Reverse collection |
| --- | --- | ---: | ---: | ---: |
| Retained rate-feasible path with preview | Complete | 39/40 | 110/914 | 82.77% |
| Matched outgoing stance easing | Complete | 38/39 | 106/915 | 89.73% |
| Stance easing and frozen-pose swing | Fusion stop at 39.305 s | 40/41 | 122/919 | 82.70% |
| Stance easing and moving-plane swing | Complete | 38/40 | 132/921 | 87.10% |

The swing count can change with cadence and support order. The matched
middle-left foot missed the 1 mm threshold in each row. The moving-plane
trial halved its middle-half mean normal load from 0.35 N to 0.17 N and
had a second miss on that foot at 38.685 s.

Replaying the issued joint commands shows where the clearance went.
In the combined trial, at 145 ms the free-actuator model had 5.41 mm
of toe lift in the release frame and the measured joints had 7.93 mm
in that same frame. Fitting the body-frame up direction from all six
FK feet and the synchronized collision spheres accounted for
5.26 mm of clearance loss from tilt and 2.62 mm from height change.
The measured collision sphere was 0.01 mm below the plane at that
sample. The six-foot fit residual was 0.11 mm RMS. Constant angular
and vertical rates from release predicted the combined pose effect to
within 0.30 mm at 100, 145 and 200 ms on this trial. The rates and
support exchange need testing on other releases before using this as
an execution criterion.

The moving-plane candidate used those release rates in the offline
fit and set the landing height from the forecast plane. It kept
the landing retreat within 12 mm and predicted 2.12 mm of
clearance after stance easing. Live separation still peaked at
0.01 mm. At 145 ms the predicted pose effect alone was 0.57 mm
optimistic. The free-actuator model and the body forecast cannot
qualify a candidate by a small positive clearance margin.

Across 42 to 43 ordinary reverse releases with synchronized traces,
the constant-rate forecast reduced the 90th-percentile clearance
error attributable to the body pose from 3.02 to 1.80 mm at one-quarter
of the swing, from 6.84 to 4.85 mm at midpoint, and from 10.08 to
9.70 mm at three-quarters. The known front-left candidate's midpoint
pose error increased from 0.58 to 1.35 mm. Use this as a short lookahead
and measure the remaining error after support exchange. A single
extrapolation through the full swing is too uncertain for a clearance
gate of 1 mm.

The stance-easing and alternative path experiments are archived as
matched patches. Both existing flag settings were replayed with the
retained read-only preview. Each matched all 12,000 physics records of its
previous corresponding run. Five focused locomotion tests passed.
The raw traces, offline executables, matched patches and run commands
are in
`/home/volly/pico/hexapod-evidence/wave-stance-preview-20261112.0r6r9F`.


## Refreshed ground reference and swing deadlines (2026-11-12)

The matched middle-left test carried the same rate-feasible path into
ground coordinates using the release pose and rates. Its touchdown
point was committed in that frame. Each control tick used the latest
body pose and a one-tick motion forecast to map the reference into the
current body frame. The command was limited from the last issued angles
using the directional 4 rad/s bounds. All variants used the same
60-second route, the same support gate, and the existing simulator
actuator settings. These were fixture tests at the 36.035 s release.
The first six path tests included the earlier 80 ms stance easing.

| Trial | Reverse clearance | Middle-half contact | Reverse collection | Middle-left peak at 36.035 s |
| --- | ---: | ---: | ---: | ---: |
| Retained rate-feasible path | 39/40 | 110/914 | 82.77% | 0.01 mm |
| Refreshed pose, elapsed-time path | 38/40 | 123/918 | 87.94% | 0.14 mm |
| Refreshed pose, earlier vertical rise | 38/40 | 138/916 | 87.05% | 0.03 mm |
| Refreshed pose, live gait phase | 35/41 | 208/913 | 79.09% | 0.14 mm |
| Live phase and earlier vertical rise | 35/41 | 218/924 | 86.88% | 0.01 mm |
| Live phase, independent joint-rate projection | 38/40 | 126/922 | 87.58% | 0.11 mm |
| Live phase, independent projection and actuator-response compensation | 37/40 | 151/918 | 86.83% | 0.02 mm |
| Earlier stance unload | 38/39 | 114/908 | 87.98% | 0.08 mm |

All eight runs completed the route. Each row counts its own scheduled
swings. The earlier stance-unload trial started 120 ms before nominal
release and asked for up to 8 mm above the remembered ground. The
adjusted release posture could not fit the frozen candidate's two
rate-feasible segments, so that trial used the ordinary swing path.

The elapsed-time path never issued the committed touchdown. Its final
swing sample was at 240 ms and the candidate's reserved arrival was
266 ms. In the live-phase trial the last two command samples used the
same ground touchdown point. This resolved the reference timing and
still produced only 0.14 mm of clearance. It also increased contact in
subsequent swings. The late stance unload cut the outgoing foot's mean
normal load in the final 40 ms from 0.64 N to 0.25 N and still left it
on the ground through swing.

The live-phase trial recorded 147 healthy actuator substeps on the
matched swing. The wire targets match the issued commands after servo
calibration. No middle-left motor hit its torque envelope. Peak usage
of available torque was 11.4% coxa, 4.6% femur and 7.6% tibia. Peak
measured tibia rate was 4.78 rad/s and its peak tracking error was
0.42 rad. The command was already reaching the configured 4 rad/s
slew bound. Middle-right and front-left together carried about 12 N
of the total 14 N during the first 100 ms in all three compared
plants. A lighter outgoing foot did little to change the distribution
across the other planted feet.

The retained feasibility screen logs `[wave-swing-slot]` when a
measured slot closes, including whether the next sample returned to
planned stance or interrupted swing. In the 42 reverse exchanges
with recorded returns, the median absolute duration error was
23.75 ms. Eighteen finished more than one 5 ms tick earlier than the
release-time estimate, and 20 finished more than one tick later.
Middle-left's 263.12 ms forecast closed at 250 ms on the retained
path. The successful front-left candidate had 240 ms against a
231.22 ms forecast.

The refreshed-path experiments are archived. The baseline execution
with the new timing diagnostic reproduced all 12,000 physics records.
Next, test whether the support legs can limit the clearance loss
during load transfer at the same swing command. Keep the rate and
contact guards, and check the next support exchange as well as the
targeted toe. Evidence and reconstruction commands are in
`/home/volly/pico/hexapod-evidence/wave-ground-refresh-20261112.EbMPb0`.


## Matched support exchange and receiver reach (2026-11-12)

Captured the native scenario's simulator command stream and joint
rate trailers. The capture matched all 12,000 physics records of
the retained route. Replaying the capture from simulator startup
matched all 7,369 physics records through the support exchange.
The intervention altered only selected supporting feet's joint
targets and rates. Middle-left's three angles and three rates stayed
byte-for-byte identical throughout. The replay used current raw
contacts to gate support corrections, the 4 rad/s wire rate, and a
reachable return to the baseline targets before each supporting leg's
next swing. Depth requests were limited to the reachable vertical
stroke.

The strongest result came from extending the two loaded support feet,
middle-right and front-left, toward the ground by up to 5 mm. This
improved middle-left clearance on the captured phase window, but left
the right-front receiver too high to land on time. Pitch and roll
corrections about the projected receiver preserved more of the
touchdown timing with smaller gains in outgoing clearance.

| Matched replay | Peak clearance in captured middle half | Time above 1 mm | Right-front first contact after release | Right-front peak normal impulse |
| --- | ---: | ---: | ---: | ---: |
| Reference | 0.01 mm | 0 ms | 125 ms | 0.0262 N·s |
| Extend both main supports up to 4 mm | 0.86 mm | 0 ms | 255 ms | 0.0287 N·s |
| Extend both up to 5 mm | 1.78 mm | 15 ms | 265 ms | 0.0302 N·s |
| Extend both up to 6 mm, fade from 65 ms | 1.29 mm | 5 ms | 205 ms | 0.0419 N·s |
| Receiver-centred pitch, bounded return | 0.19 mm | 0 ms | 175 ms | 0.0285 N·s |
| Receiver-centred pitch and roll, bounded return | 0.06 mm | 0 ms | 135 ms | 0.0352 N·s |
| Extend both up to 5 mm and transport receiver height | 1.69 mm | 15 ms | 195 ms | 0.0484 N·s |
| Also allow reachable inward receiver placement | 1.87 mm | 15 ms | 195 ms | 0.0575 N·s |

For the 5 mm support replay, the chassis pose contributed 7.72 mm
of additional toe height at 185 ms. The changed leg configuration
under load offset 5.95 mm of that gain, leaving 1.77 mm of additional
physical clearance with identical commands. This confirms a coupled
body and leg response. The paired receiver screen transported the
captured vertical target using the live pose. It clipped 26 of 69
receiver commands to the reachable stroke. Allowing an inward
placement of up to 12 mm used 7.75 mm at most and reduced clipping
to eight commands. First contact remained at 195 ms and the peak
impulse grew further.

The full-route screens inserted the same 81 captured packets around
the exchange while live estimation and gait continued. The simulated
poses matched the corresponding offline replays through the window.
Control returned to the live commands under the 4 rad/s limit. The
support-only trial rejoined in 100 ms and the paired trial in 635 ms.
These handoffs are part of the measured full-route response. They
limit what the paired trial says about a continuously live planner.

| Full route | Reverse clearance | Middle-half contact | Reverse collection | Targeted peak in live middle half |
| --- | ---: | ---: | ---: | ---: |
| Reference | 39/40 | 110/914 | 82.77% | 0.01 mm |
| 5 mm support replay and live handoff | 38/39 | 107/911 | 87.84% | 0.45 mm |
| 5 mm support and receiver replay, then live handoff | 34/40 | 155/920 | 87.31% | 0.36 mm |
| 5 mm support adjustment in the live controller | 38/39 | 84/903 | 88.90% | 0.59 mm |

All four routes completed with zero held or unsupported samples.
The live middle-half window moved from 65–185 ms to 50–160 ms in
both hybrid runs. The same physical toe separation therefore occurred
after the scored clearance window. Support-only reached 3.63 mm at
phase 0.985 and the paired run reached 2.98 mm at phase 0.929.

The live-controller trial applied the same depth envelope only while
the support feet were in planned stance and contact. All swing
commands came from the live controller. It improved overall reverse
collection and contact incidence, but the targeted toe still missed
clearance and the right-front receiver first contacted at 260 ms.
The temporary controller patch was removed and the release binary
rebuilt. Five focused locomotion tests passed.

The experiment files and capture checksums are in
`/home/volly/pico/hexapod-evidence/wave-support-exchange-20261112.AhGPtV`.


## Coordinated support, liftoff and receiver touchdown (2026-11-12)

The coordinated screen used the same captured exchange at 36.035 s.
The unmodified replay again matched all 7,369 physics records. The
trial prepared middle-left's stance exit, advanced front-right's
descent toward a committed ground point, and applied a bounded
support adjustment to middle-right and front-left. It transformed
the ground references with the current pose and a one-tick forecast.
The offline command projection used the 4 rad/s rate and reserved
enough joint travel to return to the original commands at the
handoff. The test used recorded contact points as fixture inputs.
The controller still needs to select those points from live data.

| Captured exchange | Middle-left peak in captured middle half | Time above 1 mm | Front-right first contact | Front-right peak normal impulse |
| --- | ---: | ---: | ---: | ---: |
| Reference | 0.01 mm | 0 ms | 125 ms | 0.0262 N·s |
| Earlier receiving path only | 0.07 mm | 0 ms | 100 ms | 0.0245 N·s |
| Outgoing path only | 0.11 mm | 0 ms | 125 ms | 0.0250 N·s |
| Both paths and 3 mm support extension | 0.27 mm | 0 ms | 140 ms | 0.0460 N·s |
| Both paths and 5 mm support extension | 1.71 mm | 65 ms | 165 ms | 0.0429 N·s |
| Earlier descent with 5 mm support extension | 1.30 mm | 35 ms | 120 ms | 0.0433 N·s |
| Earlier descent with longer landing hold and preload release | 1.30 mm | 35 ms | 120 ms | 0.0349 N·s |

The faster receiving path started 125 ms before middle-left's release
and set its ground reference before that release. Actual contact
occurred at 120 ms. Its own swing still reached 10.39 mm in
the captured middle window. The initial contact impulse was
0.0255 N·s. The larger 0.0433 N·s peak occurred at 265 ms as the
command returned to the old stance trajectory. Holding the new
ground point through the transfer and easing normal preload after
contact cut that peak without delaying first contact.

The packet-insertion route matched all 7,269 captured/modified
records through the intervention. Middle-left cleared 1.30 mm in
the live phase window. The route stopped later at 38.005 s with
an invalid completed height/velocity observation and a healthy bus.
Live handoff took 555 ms under the joint-rate bound. The native
controller trials removed that packet handoff and kept the existing
gait and actuator guards. Each trial completed the full route.

| Native route | Targeted middle-left clearance | Front-right first contact | Next rear-right clearance | Reverse clearance | Middle-half contact | Reverse collection |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Reference | 0.01 mm | 125 ms | 15.07 mm | 39/40 | 110/914 | 82.77% |
| Coordinated references | 1.78 mm | 120 ms | -0.09 mm | 34/41 | 196/927 | 86.00% |
| Carry landing and ease preload | 1.78 mm | 120 ms | 0.59 mm | 39/40 | 122/912 | 81.74% |
| Also recover unloaded middle-right | 1.79 mm | 120 ms | 10.04 mm | 38/40 | 129/914 | 85.34% |

The first downstream hold was localized to the loss of middle-right
while it remained scheduled for stance. In the initial coordinated
run its physical clearance reached about 9 mm while its ordinary
stance target was about 17 mm above the remembered ground and at the
workspace limit. Removing rear-right from the remaining supports
gave a negative liftoff margin and held it for 85 ms. The recovery
trial targeted the observed ground from the unloaded foot's measured
horizontal position. That position was reachable with zero inward
retreat. In the 110–460 ms window the time without contact fell from
225 ms in the carry trial to 95 ms. Rear-right's hold fell from
85 ms to 20 ms and its swing cleared 10.04 mm. Front-right's peak
normal impulse over the same exchange fell to 0.0261 N·s, near the
0.0262 N·s reference.

Two later misses remain in the recovery route. Front-left was held
for 70 ms while front-right lacked support during its scheduled
stance. The subsequent two-exchange trace established that front-right
had already touched down and carried load. Rear-left dragged during an
authorized swing with a positive support margin. It still needs a
trajectory that produces clearance within its actual pose and time budget.

The trial controller changes were removed and the release binary
rebuilt. Five focused locomotion tests passed. The matched fixtures,
command checksums, scripts and temporary live patches are in
`/home/volly/pico/hexapod-evidence/wave-coordinated-exchange-20261112.PKLtpl`.


## Two-exchange support preview (2026-11-12)

The opt-in native WAVE preview forecasts the next two scheduled
liftoffs at the current cadence and transports world points with
the measured body twist. It refreshes every 40 ms. For each release
it records the reachable stance-exit posture and directional joint
travel through the nominal lift and landing. For each possible
support it records the role, contact age, reach reserve, latest
issued and measured gaps above ground, and command travel to the
forecast target. A measured descent rate can provide a short
height-crossing estimate. The continuing and conditional hull
margins use body origin as their reference. Predicted arrivals
have no authority over the runtime support polygon.

An unloaded receiver can get a single candidate ground reference
across both exchanges. The search preserves ground height and
tries the nominal point and 3, 6, 9 and 12 mm inward. A candidate
requires IK at touchdown and at each scheduled release where it
would support. It also requires sufficient directional command
travel by the first of those releases. This is an endpoint and
timing screen. Intermediate tracking and force transfer still
require live evidence. The suggested world point is logged only.
In the measured reverse window, 48 reference and 42 coordinated
receiver snapshots selected a nonzero inward shift. When both
releases depended on the same receiver, they shared the same
world point.

The reference and coordinated recovery routes each matched all
12,000 physics records from their corresponding pre-preview run.
For the reverse section, each had 202 previews of each event.
All 404 identified the scheduled outgoing leg in the right order.
The table reports median absolute error in the time of the
scheduled swing transition, including events that the liftoff
guard subsequently held.

| Forecast | Reference | Coordinated recovery |
| --- | ---: | ---: |
| First release with up to 80 ms lead | 3.27 ms | 3.70 ms |
| First release beyond 80 ms | 10.86 ms | 9.86 ms |
| Second release | 32.66 ms | 32.66 ms |

The two cases separate reach from load retention.

- For the original middle-left miss the forecast stance anchor
  was already outside IK reach at 110, 70 and 30 ms before
  release. The last sample predicted about 24 ms to release
  and could give no outgoing travel bound from that anchor.
- In the coordinated case, middle-right was still loaded at
  the 85 ms preview before rear-right's release. Its observed
  anchor was geometrically reachable and the issued toe was
  17.54 mm above that reference. At the 45 ms preview the role
  changed to recovering. The observed toe was 2.59 mm above
  ground and the direct command bound was 54.79 ms against
  40.60 ms of predicted lead. The live liftoff check held.
- Front-right had positive normal load at 37.425 s and again
  from 37.560 through 37.655 s during the later stance. It
  unloaded before front-left's 37.760 s release and next carried
  load at 37.815 s. At the 75 ms preview it was classified as
  recovering with its toe within 0.04 mm of the reference.
  A reachable toe and a small ground gap were insufficient
  to establish support.
- Rear-left's later swing stayed authorized. Its last preview
  estimated 229 ms of directional travel through the nominal
  waypoints against a 177 ms slot. That bound identifies a
  different issue from the support holds.

At the second release, 226 of 228 reference receiver predictions
with a reachable target and sufficient direct command travel
were carrying load at the scheduled transition. The same check
gave 197 of 210 in the coordinated recovery run. A reachable
candidate can help plan placement. The planner still needs
evidence that contact has settled and can persist during the
following release.

Enable `HEXAPOD_NATIVE_WAVE_EXCHANGE_PREVIEW=1` alongside
`HEXAPOD_NATIVE_WAVE_SWING_FEASIBILITY=1` for audit or `=2`
for the existing swing experiment. Output is the versioned
`wave_exchange_preview` JSON trace. Six focused tests passed.
The matched route logs and analysis scripts are in
`/home/volly/pico/hexapod-evidence/wave-two-exchange-preview-20261112.vYjM1q`.


## Support retention and a cadence reserve across two swings (2026-11-12)

The later front-right stance was replayed from the coordinated
recovery route. The capture matched all 12,000 prior physics records.
The unmodified command replay matched all 7,802 records through the
local screen. Each variant changed front-right's commands and left
all other angles and rates byte-for-byte identical. The landing
reference came from its first loaded pose. It was eased in over
80 ms and transformed from world to body coordinates on each tick.

| Front-right stance reference | Loaded frames near front-left's release | Mean normal load | Load one tick before release |
| --- | ---: | ---: | ---: |
| Captured commands | 0/21 | 0.048 N | 0.000 N |
| Measured world anchor | 1/21 | 0.066 N | 0.000 N |
| World anchor and 1 mm preload | 19/21 | 0.194 N | 0.072 N |
| World anchor and 2 mm preload | 21/21 | 0.253 N | 0.074 N |
| World anchor and 3 mm preload | 14/21 | 0.591 N | 0.792 N |
| Original XY and 2 mm preload | 20/21 | 0.472 N | 0.792 N |

The 2 mm world-anchor variant retained support through the release
window. With front-left's commands fixed, its toe still dragged.
The live version let the existing gate decide liftoff. Front-left's
hold fell from 70 ms to zero. Its clearance was only 0.05 mm and
the altered support sequence introduced a short middle-right swing.

The authorized rear-left miss was investigated separately. In the
captured state, joint motion raised its toe 11.77 mm relative to
the release body orientation by 150 ms. Body height rose 1.47 mm
and tilt lowered the toe by 13.15 mm. The physical clearance was
-0.01 mm. A 12 mm shorter landing with late-stance relief reduced
the direct waypoint travel from 238 ms on the nominal path at
release to 117 ms for that fixture. The corresponding toe still
peaked at 0.13 mm in the scored middle half. Up to 24 mm of
shortening, a lift-and-replace path, and rear-support offsets with
the same shortened swing commands also missed 1 mm.

The live cadence screen reduced cadence by up to 25% with a smooth
ramp starting before release. With matching planar speed scaling,
rear-left cleared 5.33 mm for 80 ms above 1 mm in the scored
window. Applying that reserve late in the retained-support route
cleared rear-left, with the front-left and middle-right misses
already underway. Starting the reserve before front-left's
release cleared all three.

| Full native simulation route | Reverse swings clearing 1 mm | Middle-half contact | Reverse collection |
| --- | ---: | ---: | ---: |
| Coordinated recovery reference | 38/40 | 129/914 | 85.34% |
| Front-right retention | 38/41 | 118/930 | 87.90% |
| Rear-left cadence reserve | 38/39 | 121/905 | 88.17% |
| Rear-left cadence and speed reserve | 38/39 | 123/909 | 87.76% |
| Retention and late cadence reserve | 38/40 | 105/922 | 86.95% |
| Retention and reserve before front-left | 39/39 | 96/922 | 87.85% |
| Retention and preview-triggered reserve | 39/39 | 92/926 | 87.97% |
| Early-transfer perturbation reference | 38/41 | 177/923 | 83.83% |
| Perturbed retention and fixed reserve | 37/40 | 171/940 | 83.83% |
| Perturbed retention and preview-triggered reserve | 36/40 | 195/934 | 85.62% |

In the preview-triggered trial the window selected the exchange
under test. Within it, the forecast selected front-left and
middle-right and requested the tested 25% reserve at 37.610 s.
The cap began easing out after those two observed swing phases
finished, at 38.460 s. The same trigger ran on the perturbed route.
The earlier exchange was audited separately. Here release is the
first tick using swing kinematics. Middle-left reached it 45 ms
earlier after the perturbation. The recorded override started at
the same timestamp, 5 ms after release in the reference and 50 ms
after release in the perturbation. Its fixed starting point was
7.3 mm from the observed middle-left toe in the reference and
12.4 mm away after the perturbation.

| Time or clearance relative to middle-left release | Reference | Early-transfer perturbation |
| --- | ---: | ---: |
| Front-right gap at release | 9.7 mm | 13.5 mm |
| Front-right planned stance entry | +20 ms | +15 ms |
| Front-right first positive normal impulse | +125 ms | +185 ms |
| Middle-left first clearance above 1 mm | +135 ms | None within 250 ms |

The pre-release preview classified front-right as still in swing at
middle-left's release in both traces. Its nominal stance entry was
105–170 ms ahead of first load, so stance phase alone would start
support retention too early. Start the outgoing reference from
the actual swing transition and measured toe, and key receiving
support to observed touchdown. Test both before reintroducing
the later cadence reserve. The two timings and geometry changed
together in this comparison, so the captures do not isolate how
much clearance each change cost.

The trial controller changes were removed. The two-exchange
preview retains `cadence_scale_from_travel`, the ratio of
available swing time to nominal directional waypoint time for
an over-budget swing. This time-only estimate is advisory.
A cadence change also changes motion and support and needs live
verification. The release build and focused tests passed, and
the advisory replay matched the preceding 12,000 physics records.

The command captures, trial patches, scores and reconstruction
scripts are in
`/home/volly/pico/hexapod-evidence/wave-durable-support-20261112.HZBvQ7`.

## Live release and receiving-foot handoff (2026-11-12)

The controller was tested on the 60 s native simulation route with
the earlier coordinated recovery reference and its early-transfer
perturbation. Fresh control runs matched all 12,000 physics records
of both prior captures. The trial window identified the exchange
under study. The outgoing change used the actual transition to
swing kinematics. The receiving change used scheduled phase and
observed contact inside that window.

| Trial | Middle-left mid-swing peak, reference / perturbed | Front-right first load after release, reference / perturbed | Reverse clearance count, reference / perturbed |
| --- | ---: | ---: | ---: |
| Coordinated recovery control | 1.79 / 0.06 mm | 125 / 185 ms | 38/40 / 38/41 |
| Start on actual release | 1.72 / 0.09 mm | 120 / 180 ms | 40/40 / 35/41 |
| Actual release and measured toe, bounded 12 mm lift stroke | 2.50 / 0.02 mm | 125 / 185 ms | 38/40 / 38/41 |
| Also select front-right landing from the live plan, retain after observed contact | 3.06 / 0.10 mm | 140 / 165 ms | 37/41 / 37/40 |

Starting at the actual release removed the 50 ms command delay in
the early-transfer capture. Each change still missed the
perturbed clearance gate. The measured start improved the local
reference swing by 0.71 mm and introduced later misses. The live
receiver change cut the early-transfer front-right gap at release
from 13.5 to 7.4 mm, yet first load still came after the scored
middle half. Reference reverse collection for the phase-only run
was 82.34%, versus 85.34% for the control.

On the perturbed live-landing run the selected point required
126 ms of directional command travel with 118 ms left in the
receiver's scheduled flight. The pre-rate Cartesian target was
already 1.7 mm below the estimated ground at outgoing release.
The physical foot was 7.4 mm above the plane and the front-right
coxa was 0.30 rad behind its issued angle. This measures an
end-to-end touchdown delay after target generation. Scheduled
stance entry and joint travel bounds both overstate the support
available at release.

Two descent variants chose the landing point that minimized the
larger of issued-state and measured-state joint travel. One also
started the vertical approach no higher than the measured toe.
The latter reduced the perturbed release gap to 4.1 mm, but both
first loaded at +175 ms and middle-left remained under 0.18 mm.
The perturbed routes cleared 32/41 and 33/41 swings. Both
reference runs stopped around 36.8 s because the completed native
estimate lacked valid height and velocity after a later exchange.
The simulator reported healthy or recovered solves through
those stops.

### Reserve time before the handoff

A separate trial ramped down planar speed by 25% while middle-left
was still in stance, with front-right in swing and its contact
absent. The live phase forecast armed it 168–170 ms ahead of the
scheduled release. The second variant applied the same scale to
cadence. Both used the live landing trial above and returned
demand smoothly after the observed exchange.

| With live landing | Middle-left peak, reference / perturbed | Reverse clearance count, reference / perturbed | Reverse collection, reference / perturbed |
| --- | ---: | ---: | ---: |
| No reserve | 3.06 / 0.10 mm | 37/41 / 37/40 | 84.22% / 85.83% |
| Planar speed only | 3.97 / 0.35 mm | Stopped / 36/40 | Partial / 85.81% |
| Planar speed and cadence | 8.04 / 6.33 mm | 38/38 / 35/39 | 87.21% / 91.64% |

The paired reserve increased middle-left's perturbed swing from
210 to 325 ms relative to the coordinated control. Its toe stayed
above 1 mm for 110 ms in the middle half. Front-right first took
load at +145 ms, 40 ms earlier relative to release. Both routes
completed with 12,000 physics records and no held or unsupported
states. Each ran two fewer scheduled reverse swings than the
coordinated control. One perturbed front-left miss preceded the
reserve and three misses followed the repaired exchange.

The first later miss was front-left after a 90 ms release hold.
During that hold front-right was nominally in stance and unloaded,
and its toe rose from 2.6 to 6.1 mm while front-left carried about
6 N. Front-right had previously taken load in that stance.

### Retain load through the following release

The next trial armed when front-right returned to observed stance
contact after its next flight. It eased to the measured world
point with 2 mm of vertical preload and faded after front-left's
following swing. On the perturbed route front-right's gap one tick
before front-left released fell from 6.12 to 0.89 mm. Front-right
still had zero load over all 19 ticks leading into release.
The pre-rate target had been below the estimated floor throughout
that hold. The physical support did not keep up. Front-left still
held 90 ms and peaked at 0.01 mm.

The full reference remained 38/38 with 93.99% collection, versus
87.21% without the extra retention. The perturbed route improved
from 35/39 to 36/39, with collection changing from 91.64% to
90.79%. Neither result qualifies a general handoff change. The
outgoing clearance needs a durable, reachable receiving stance
before release and time reserved for the following swing. A world
anchor and extra preload alone did not produce that support.

A repeat captured the issued joint targets and matched all 12,000
physics records. On the 20 ticks covering the later release,
the pre-rate and issued world toe heights agreed within 0.001 mm
in the same raw body pose. The issued toe was 2.63 to 2.95 mm
below the physical plane. FK from measured angles placed it
2.63 to 2.86 mm higher than the issued toe. The physical sphere
was another 0.68 to 0.90 mm higher than measured FK. The
simulation sphere, which stayed 0.49 to 0.90 mm above the plane,
remains the contact measure. Most of the missed downward
correction arose between issued and measured angles.

### Compensate receiving stance for body motion during servo response

The stance anchor was projected one servo time constant (40 ms)
farther ahead, with the existing ease-in. The commanded foot
position thus accounted for body motion over the time it took
the actuators to respond. This trial kept the same landing
reference, 2 mm preload, contact gate and rate limits.

| With retained landing | Following front-left hold, reference / perturbed | Following front-left peak, reference / perturbed | Reverse clearance count, reference / perturbed | Reverse collection, reference / perturbed |
| --- | ---: | ---: | ---: | ---: |
| One control tick of body projection | 10 / 90 ms | 3.98 / 0.01 mm | 38/38 / 36/39 | 93.99% / 90.79% |
| One control tick plus servo response | 30 / 0 ms | 1.91 / 7.48 mm | 38/38 / 38/39 | 92.88% / 86.76% |

Both runs finished. Front-right had positive load in the tick
before the perturbed front-left release. The last perturbed miss
is the earlier front-left swing at 35.110 s, before either
handoff trial arms. Front-right carried load at the beginning
and through the sampled hold on that miss. Front-left started
swing and re-entered stance kinematics for 25 ms while rear-right
was still airborne. Evaluate that brief support interruption
and the remaining time to lift on resumption. The later
front-right tracking result does not establish a fix for it.

The response compensation improves the targeted later handoff
and passes the reference clearance count. The perturbed run
still has one miss and loses 4.03 percentage points of reverse
collection against the retention trial. The tested windows and
leg pairing still belong to the fixture. This remains evidence
for the redesign.

Trial code was removed and the original server rebuilt. Six
focused tests passed. The native traces, score scripts, patches
and test binaries are in
`/home/volly/pico/hexapod-evidence/wave-live-handoff-20261112.n38zVQ`.

## Resuming an interrupted swing (2026-11-12)

The last miss in the prior perturbed handoff trial was the first
front-left swing at 35.110 s. The controller returned it to
stance for 25 ms while rear-right was descending, then resumed
at 35.160 s. At initial release the nominal waypoint travel
required 554 ms and the shortest screened candidate 326 ms,
against a 209 ms slot. At resumption the corresponding values
were 232 ms and 211 ms against 178 ms. The original swing was
already infeasible under the joint-rate screen before the hold.
The final scheduled swing lasted 295 ms as cadence changed live.

The captured command replay matched every state through the
35.620 s cut. Local trials preserved all five other legs'
angle and rate fields, the 4 rad/s bound and the final captured
target. Seven short joint-space paths changed the outgoing
commands only after support authorized release again. All stayed
below 1 mm in the recorded middle window. The best reached
0.84 mm. A shortened path with world-frame IK recomputed from
each new pose reached 1.57 mm. Adding a 40 ms body-motion
projection reached 2.41 mm. Raising its planned apex to 18 mm
reached 4.14 mm and spent 70 ms above 1 mm. These local cases
retained recorded commands for the other feet.

The raw wire capture separates toe movement from chassis
movement. At 35.310 s, measured joints had lifted front-left's
toe 10.75 mm relative to its pose at resumption. Body orientation
subtracted 4.98 mm and body height fell 5.05 mm. The physical
sphere was only 0.30 mm above the plane. At 35.260 s the issued
target already requested 11.42 mm of clearance and the sphere
was still in contact. The test therefore needs both motion of
the body and how quickly the leg can respond after the hold.

The trial also screened a 25% demand reserve before the same
overlap on both routes, retaining the support gate.

| Reserve before front-left | Early swing peak, reference / perturbed | Reverse clearance count, reference / perturbed | Reverse collection, reference / perturbed |
| --- | ---: | ---: | ---: |
| Prior response trial | 2.06 / 0.53 mm | 38/38 / 38/39 | 92.88% / 86.76% |
| Planar speed only | 2.23 / 2.48 mm | 37/39 / 39/39 | 85.08% / 79.67% |
| Planar speed and cadence | 1.72 / 0.21 mm | Both stopped | Partial |
| Cadence only | 0.78 / 1.38 mm | 34/38 / stopped | 91.86% / partial |

Speed-only removed the 25 ms interruption and completed both
routes. The reference incurred two later misses. Three of the
four cadence-reduced routes stopped when a later completed
native estimate lacked valid height and velocity. That rejects
the same broad reserve that had helped the later middle-left
handoff. The shared support preview had a positive continuing
margin of roughly 54–57 mm on both routes 100 ms before the
early release, so that preview alone did not distinguish which
one would return to stance.

### Recover only after the interrupted leg is released

The scoped live trial seeded the resumed path from the last
issued joints and measured body pose. It shortened the predicted
landing by 12 mm, projected the fixed world waypoints 40 ms
ahead and recalculated IK on each tick. It waited for the
existing gate to authorize resumption. The original 25 ms hold
remained. The reference never armed the recovery.

| Recovery after hold | Early perturbed peak | Early perturbed contact in middle half | Full perturbed reverse clearance | Reverse collection |
| --- | ---: | ---: | ---: | ---: |
| Prior response trial | 0.53 mm | 25 loaded ticks | 38/39 | 86.76% |
| Speed reserve triggered by hold | 0.68 mm | 24 loaded ticks | 38/39 | 86.82% |
| World path, 18 mm planned apex | 4.00 mm | 12 loaded ticks | 38/39 | 89.33% |
| World path, 12 mm planned apex | 1.82 mm | 13 loaded ticks | 38/38 | 89.19% |

The 18 mm path moved the remaining miss to a later rear-left
swing, which peaked at 0.98 mm. The 12 mm path spent 60 ms
above 1 mm in the early middle window and cleared every
observed reverse swing. It ran one fewer scheduled swing than
the preceding perturbed control. Its phase-based slot estimate
was 178 ms, against approximately 209 ms of joint travel before
including an apex hold. The observed post-hold interval was
longer. A passing replay does not yet establish that the path
can meet the estimated deadline across disturbances.

The 12 mm trial repeated with all 12,000 physics records
matching. Running the same trial on the reference also matched
all 12,000 records of the prior reference and cleared 38/38.
Both results depend on the earlier coordinated handoff trials.

### Remove the leg and timestamp from the resumption trigger

The next simulation variant selected any WAVE leg that had
entered swing, returned to stance kinematics in that same
planned swing and was then authorized to release. It required
valid joint state and let an existing feasible swing plan take
precedence. The scoped resumption trigger was removed. The
earlier and later support interventions in this trial still
used fixture-specific windows.

| Route | Matched control | Resumption after observed interruption |
| --- | --- | --- |
| Reference | 38/38, complete | 38/38, identical physics |
| Early-transfer perturbation | 38/39, complete | 38/38, 89.19% collection |
| Longer early-transfer perturbation | 33/36, stopped at 38.255 s | 35/40, complete, 83.52% collection |
| Front-right-only perturbation | 33/37, stopped at 38.465 s | 33/37, identical physics through stop |

On the early-transfer route the general trigger reproduced all
12,000 physics records of the scoped 12 mm trial. On the longer
perturbation it selected front-right after a 15 ms interruption.
It got the route through the previous invalid-completed-state
stop. Five swings still missed, including the resumed one at
0.71 mm. Its predicted waypoint travel was about 318 ms for a
201 ms slot. The front-right-only perturbation produced no
eligible resumption and its estimate stopped at the same tick
as the matched control.

The trials justify an event-based resumption with live world
geometry. They leave a deadline problem. The next implementation
should search reachable lift and landing pairs with direction
and rate limits, revalidate the time to settle, and request a
bounded extension of that leg's slot when necessary. Check that
the next support exchange can carry the extension before it
commits. A global cadence reserve regressed this exchange.
Score the original, all three perturbations and the schedule of
completed and skipped swings before retaining controller changes.

The trial patches and binaries are outside the source tree.
The original controller was restored and rebuilt. The six
focused swing, support, feasibility and height tests passed.
The captures, scripts and scores are in
`/home/volly/pico/hexapod-evidence/wave-interrupted-swing-20261112.h40kya`.

## Reserving a local swing slot (2026-11-12)

In the longer early-transfer perturbation, front-right resumed
swing at 37.300 s. Middle-left entered swing 165 ms later and
the existing schedule sent front-right to stance at +180 ms.
The projected planar support hull was reconstructed from the
simulation's observed foot positions and normal impulses.
Excluding both feet, the hull margin was about 62 mm at +180 ms,
59 mm at +220 ms and 51 mm at +320 ms. The weakest sampled
margin over that interval was about 17 mm at +80 ms, when
rear-left briefly unloaded. These are retrospective observations
from the existing trajectory. They motivated testing a forward
projection with live support checks.

The test-only scheduler received a duration request from the
resuming leg. It preserved the shared gait clock and changed
only that leg's published swing phase. The longer perturbation
requested 383 ms, including 318 ms of directional travel, a
25 ms apex dwell and 40 ms of response allowance. The observed
remaining flight without the reservation was 180 ms.

| Longer perturbation | Resumed front-right mid-swing peak | Time above 1 mm in its middle half | First replant after resume | Full reverse clearance | Reverse collection |
| --- | ---: | ---: | ---: | ---: | ---: |
| World-frame resumption control | 0.71 mm | 0 ms | +245 ms | 35/40 | 83.52% |
| Continuous full-slot check | 0.71 mm | 0 ms | +245 ms | 35/40 | 83.52% |
| Initial check only, diagnostic | 5.13 mm | 145 ms | +340 ms | 35/40 | 81.25% |

The continuous check cancelled after 60 ms, before the old
deadline. Its physics matched the control. The initial-check-only
case retained the flight through +385 ms. Middle-left still
entered swing at +165 ms in each case. The extension improved
front-right and transferred drag to other steps. Its recorded
physical support stayed at three or more loaded feet excluding
front-right, with at least 46 mm of geometric hull margin through
the extended slot.

The first implementation relied on the signed support margin
without requiring three projected support points. A single
point could return a positive margin because its distance sign
was inverted. The corrected trial required three confirmed
contacts projected to remain reachable. Projecting to the full
deadline then rejected both named reservations up front.
Limiting that early projection to the next release also
rejected them before later contacts had been observed.

The waypoint search reduced the longer perturbation's predicted
travel from 318 ms to 278 ms, with the same maximum 12 mm
landing shortening. It still cleared 35/40 and increased
middle-half contact samples. The first perturbed route
stopped with invalid completed height and velocity. Selecting
waypoints on joint travel alone is insufficient for live gait.

Waiting until the normal swing actually ended preserved the
original execution until a reservation was needed. That
deferred trial admitted 25 ms of tail time on the first
perturbation. Its local clearance stayed at 1.82 mm and a later
front-left step dragged, giving 38/39 rather than the control's
38/38. It rejected the longer perturbation at +180 ms and matched
all 12,000 control physics records. In the release forecast near
that tick, rear-left and middle-right had reach margins of
-5.2 mm and -0.1 mm under the projected pose about 200 ms ahead.
At the next 40 ms preview, they were both reachable again. This
put the immediate support decision at the mercy of a moving
long-horizon pose forecast.

The single-contact sign correction was retained in
`support_assessment.cpp` and covered by a regression that checks
both the static and exclusion margins. Six focused tests passed.
The same 60 s opt-in route matched all 12,000 physics records
before and after that correction. The default-configuration
comparison matched all 4,241 physics records through the same
invalid completed estimate at 21.200 s.

### Check a rolling support window and retire on confirmed contact

The final reservation trial rechecked observed support and
reach over the next 40 ms, including the next scheduled release
when it fell inside that interval. It retired the reservation
once contact was confirmed near the requested finish. The
normal support gate still ran. The longer perturbation started
its tail at +180 ms with 43.4 mm of projected clearance after
the margin allowance. It confirmed contact and ended the
reservation at +355 ms. Its first renewed normal impulse had
occurred at +340 ms. The first perturbation already had confirmed
contact when its tail became due, so the reservation did not
change its commands. Both it and the reference matched all
12,000 control records. The front-right-only perturbation had
no qualifying interruption and matched the control through
its stop.

| Longer perturbation | Front-right peak in middle half of elapsed flight | Front-right peak under gait-phase score | Full reverse clearance | Reverse collection |
| --- | ---: | ---: | ---: | ---: |
| World-frame resumption control | 1.05 mm | 0.71 mm | 35/40 | 83.52% |
| Extend after nominal end | 5.13 mm | 0.71 mm | 34/40 | 82.18% |
| Stretch phase from resumption | 5.13 mm | 5.13 mm | 35/40 | 82.18% |

The two extension variants produced identical physics records
through the measured route. Their gait-phase scores differ
because the late-only version leaves most of the added time
near phase one. The elapsed-time measurement shows the same
physical improvement for both. The extended toe spent 135 ms
above 1 mm in its elapsed middle half, versus 5 ms in the
control. Both completed with no held or unsupported steps.

Total reverse clearance stayed at 35/40 with the stretched
phase. The transition into stance changed front-right's pre-rate
Cartesian target by less than 1 mm and the foot remained
loaded. The later rear-left swing became the new miss. At its
release, its load rose from 1.55 N in the control to 6.35 N
after the extension. Rear-right and middle-left carried about
1.1 N together, versus 8.3 N in the control. The support
polygon could carry the extension geometrically. The next
issue is getting the later stance feet to take the load before
the next leg attempts to lift.

The matched wire capture reproduced all 12,000 physics records
of the tail-extension route. At the new rear-left miss, the
Cartesian planner requested about 49 mm of lift on the first
authorized swing tick. The final issued joints still placed the
toe 3.1 mm below the floor in the same body pose. Two joints hit
4 rad/s. Directional waypoint travel was 345 ms versus a 129 ms
predicted slot. On rear-right and middle-left, the issued toe
height matched the pre-rate target. Their measured joints
placed their toes about 9.0 and 4.1 mm higher than the issued
angles predicted. The outgoing path was too costly to execute
at release and the receiving supports were still tracking under
load after the prior swing extension.

Three matched replays shortened only the later rear-left swing
after its authorized release, with a 40 ms world-frame pose
projection. They preserved the other five legs' wire commands,
the 4 rad/s bound and the final captured target. All three
remained in contact for every scored middle-half sample. The
control matched the capture through the cut. Preparing that
release earlier is the next lever. Forecast the load transfer
and the reachable lift from the current issued stance target
before authorizing the swing. Test the readiness decision
alongside the rolling slot, through the next two releases.

The slot and waypoint trial changes were removed after testing.
The original controller with the signed margin fix was rebuilt.
Captures, score scripts and trial patches are in
`/home/volly/pico/hexapod-evidence/wave-per-leg-slot-20261112.qEH8ex`.

## Prepare the outgoing foot before release (2026-11-12)

The longer perturbation's rolling-slot capture provided the
rear-left swing and all issued wire commands. An unchanged
replay matched every state through the cut at 38.720 s.
The trials kept all unrelated angle and rate fields identical
and returned the modified legs to the recorded targets under
the existing 4 rad/s limit. Preparation began 120 ms before
the recorded release. The outgoing correction eased its
command toward 1 mm below the ground. The supporting correction
asked rear-right and middle-left for 3 mm of additional
downward travel, with smooth entry and exit.

| Fixed-command replay | Rear-left load one tick before release | Rear-right and middle-left load at that tick | Rear-left middle-half peak |
| --- | ---: | ---: | ---: |
| Control | 5.88 N | 0.31 N | -0.17 mm |
| Outgoing relief | 2.03 N | 7.29 N | -0.33 mm |
| Receiving support correction | 3.34 N | 5.53 N | -0.19 mm |
| Both | 0.07 N | 9.88 N | -0.10 mm |

The combined preparation transferred load before release. Short
arcs, lift and replace, and a directional joint-rate lift
all stayed below 1 mm on the fixed command stream. A fresh
wire replay with the directional lift held coxa angle during
the first 85 ms. At +80 ms, its measured leg motion had raised
the toe 14.25 mm relative to the release chassis pose.
Orientation lowered it 12.37 mm and body height fell 1.17 mm.
The measured toe FK was still 0.29 mm below the plane. A
bounded stance tilt correction at release improved some
samples and also missed 1 mm.

The live preparation armed from the actual gait phase and
observed contacts after the preceding front-right extension.
The existing lift gate remained authoritative. The main
variant retained the nominal swing. Compared with the rolling
control, rear-left's predicted slot grew from 129 to 137 ms
and the nominal travel bound fell from 345 to 270 ms. The
actual swing grew from 155 to 205 ms. The live system adjusted
phase, body motion and the other feet in response to the
preparation. The fixed-command replay held those inputs to
their captured schedule.

| Live longer perturbation | Rear-left load at release | Rear-left middle-half peak | Whole reverse clearance | Reverse collection |
| --- | ---: | ---: | ---: | ---: |
| Rolling-slot control | 6.35 N | -0.17 mm | 34/40 | 82.18% |
| Preparation | 0.16 N | 3.86 mm | 36/40 | 83.52% |
| Preparation with longer support retention | 0.16 N | 4.95 mm | 36/40 | 83.57% |

In the main variant the two neighbouring feet carried 9.52 N
at release. The two formerly dragging late swings cleared,
including middle-right. The optional lift-and-place branch
produced no new path in this live case and gave the same
local and aggregate scores as preparation alone. The reference
and the first perturbation matched all 12,000 earlier physics
records because no qualifying prior extension armed the
preparation. The remaining four misses in the longer route
require further work.

The live main variant and its repeat matched all 12,000
physics records. A second capture matched as well. A separate
run used the stretched-phase score from the preceding batch.
Its physics also matched the main variant. It cleared
37/40 versus 35/40 in the matched stretched-phase control. In the
live wire capture, the issued toe was still 36.1 mm above
the plane at +140 ms and 25.1 mm above it at +160 ms.
Measured toe FK reached 4.65 mm at +160 ms, even though
body orientation took away 17.92 mm of the local 23.09 mm
lift. The live controller continued the ascent after the
fixed-command swing's normal end. This comparison changes
both target geometry and the duration. It does not isolate
one as the sole cause.

### Select the next preparation

A follow-on trial selected the same-row opposite foot and
a planted adjacent foot on the same side to receive load.
It used current release lead and measured support. It
reproduced the rear-left result with the rear-left scope.
The front-left scope prepared the earlier swing after the
extension. It cut front-left's load at release from 4.62 N
to 3.89 N and its toe still dragged. Preparing both legs
also left front-left grounded and moved rear-left below
the clearance gate again.

| Live selection on the longer perturbation | Reverse clearance | Reverse collection |
| --- | ---: | ---: |
| Rear-left | 36/40 | 83.52% |
| Front-left | 35/40 | 81.73% |
| Both | 35/40 | 81.61% |
| Every eligible leg after the slot | Stopped at 39.375 s | Partial |

The unrestricted selection sometimes armed with less time
than its 85 ms support ramp, including one attempt at
0.1 ms of predicted lead. It also changed earlier releases
that were already clearing. A later completed estimate
lacked height and velocity. The known rear-left improvement
needs a more selective release criterion.

Requiring at least the 85 ms ramp lead allowed every route in
that comparison to finish. Adding a directional travel shortfall
as a second filter left the reference and first perturbation
identical to their controls. Both broader variants cleared
36/41 on the longer route under the tail-phase score, with
81.12% and 81.16% collection respectively. Neither selected the
later rear-left release after their earlier preparations changed
the support sequence. Travel shortfall identifies a swing
planning problem. It does not identify which stance feet can
actually assume the load in time.

The targeted rear-left preparation is the stronger prototype.
Compare measured support and issued toe readiness before
committing each transfer. Score the following releases and
route collection so a local gain does not move the drag to
another step. The next case is the front-left release that
still carried 3.89 N after the geometry-based preparation.
Its support pair only accepted part of the load, so inspect
which receiving foot can take the remainder before changing
its swing duration.

The experimental controller changes were removed. The restored
server was built and all six focused tests passed. Captures,
patches, and score scripts are in
`/home/volly/pico/hexapod-evidence/wave-prepare-release-20261112.odIu6v`.

## Transfer front-left's load before its swing (2026-11-12)

In the longer perturbation with rear-left preparation, front-left
still carried 4.62 N at release. Rear-right was 4.63 mm above
the plane and still descending. The other four contacts could
geometrically carry the normal load: the measured normal-force
centre lay about 65 mm inside their hull. Front-right was
planted but carried only 0.82 N. Middle-right already carried
5.72 N. The wire capture showed about 2.7 mm of vertical
tracking error on front-right and 12.4 mm on middle-left at
release. Their rate-limited targets preserved the planned toe
height. Front-left's first issued swing target still requested
6.7 mm below the plane, with femur and tibia at the rate limit.

The capture was replayed with the same unrelated wire fields
and a bounded return to the original targets. Outgoing relief
eased front-left's command toward 1 mm below the floor. Each
support test added 3 mm of downward target to its selected
receivers, starting before release. The control matched every
state through the 38.280 s cut.

| Preparation in the fixed-command replay | Front-left load at release |
| --- | ---: |
| Control | 4.62 N |
| Front-left relief alone | 2.77 N |
| Relief and front-right | 1.63 N |
| Relief and middle-left | 1.97 N |
| Relief and middle-right | 3.61 N |
| Relief and rear-left | 2.88 N |
| Relief, front-right and middle-left | 1.24 N |
| Relief, front-right and middle-left at 4.5 mm | 0.63 N |

Front-right was the strongest individual receiving correction.
Middle-left complemented it. Anchoring front-right to a fixed
world point with 40 ms of pose projection accepted less load
than the relative downward correction in this case. The deeper
paired support still dragged with the original swing commands.
With a compact lift and replace from the last issued toe,
the 3 mm pair cleared 2.75 mm and the 4.5 mm pair cleared
3.52 mm. These are physical middle-half peaks from the
matched local replay, with the other feet's schedule fixed.

Adding 6 or 12 mm of forward landing travel to the 4.5 mm
pair still cleared 3.67 and 3.70 mm in replay. The directional
travel estimate for the 12 mm version was about 133 ms
before dwell and tracking. Retaining more of the original
landing also cleared locally, but its predicted joint travel
alone was 276 ms against 235 ms of available swing time. It
could not be treated as a feasible end-to-end trajectory on
clearance alone.

### Live transfer and compact flight

The live trial armed 137 ms before front-left's expected
release. It used current contact and a positive support
margin, kept the existing release gate and left the later
rear-left preparation active. The two compact paths had
about 136 to 140 ms of directional waypoint travel before
dwell. All cases finished the route. The reference and first
perturbation had no qualifying transfer, and matched their
earlier physics records.

| Longer perturbation | Front-left load at release | Front-left middle-half peak | Reverse clearance | Reverse collection |
| --- | ---: | ---: | ---: | ---: |
| Rear-left preparation control | 4.62 N | -0.004 mm | 37/40 | 83.52% |
| 3 mm relative correction and compact flight | 3.04 N | 0.043 mm | 35/40 | 82.32% |
| 4.5 mm relative correction and compact flight | 3.12 N | 0.006 mm | 36/40 | 82.74% |
| 4.5 mm relative correction with the nominal swing | 3.94 N | -0.0001 mm | 36/40 | 81.58% |

The live planner countered part of the relative correction.
Front-right's target was 2.45 mm below its estimated ground
at release in the 4.5 mm compact trial. It was 2.99 mm below
ground at the corresponding control sample. Middle-left
did receive a deeper target. In the local replay the
original issued stance stream was fixed, so it preserved
the added downward travel on both receivers.

### Ground-relative support target

The next live trial held a minimum commanded depth from
the start of preparation, relative to the observed ground,
with a smooth ramp and fade. All four variants finished the
route.

| Minimum-depth trial | Front-left load at release | Front-left middle-half peak | Reverse clearance | Reverse collection |
| --- | ---: | ---: | ---: | ---: |
| Both receiving feet | 2.66 N | 0.004 mm | 36/40 | 82.62% |
| Front-right only | 2.65 N | -0.023 mm | 37/40 | 83.23% |
| Front-right only with 40 ms pose projection | 2.65 N | -0.023 mm | 37/40 | 83.23% |
| Front-right with projection and 12 mm swing advance | 2.65 N | -0.080 mm | 36/40 | 82.49% |

The minimum requested depth still did not appear in the
front-right toe command. An instrumented repeat traced the
target through reach projection. At front-left release the
front-right target moved from 1.25 mm to 9.87 mm below its
estimated support height. Both the 4 mm reach inset and
exact IK accepted the request. The emitted target was only
2.11 mm below that same height. The later touchdown-retention
stage assigns its own anchored position, with the original
stance target weighted by its fade. During the hold its fade
is zero, so it replaces the earlier preload. The inward
adjustment trial needed no adjustment at release.

### Apply preload to the final anchored stance target

The same controller trial applied preparation after the
touchdown-retention stage. Front-right emitted its full
8.19 mm depth at front-left release. Its measured normal
load rose from 0.82 N in the control to 3.18 N. The
front-left swing lifted in both variants.

| Longer perturbation | Front-left release load | Front-left middle-half peak | Reverse clearance | Reverse collection | Full route |
| --- | ---: | ---: | ---: | ---: | --- |
| Rear-left preparation control | 4.62 N | -0.004 mm | 37/40 | 83.52% | Complete |
| Ground-relative minimum after retention | 1.25 N | 1.90 mm | 38/40 | 85.35% | Complete |
| Relative offset after retention | 1.25 N | 1.52 mm | 38/40 | 82.53% | Stopped |

The ground-relative version held front-left above 1 mm for
55 ms in the scored window and preserved the later rear-left
clearance, with a smaller margin of 1.24 mm versus 3.86 mm
in the control. The relative version stopped after the
reverse segment, at 39.730 s, when native fusion rejected
a completed state with invalid height and velocity. That
run is rejected.

Both remaining reverse misses in the completed route belong
to rear-left and precede the front-left transfer. At 35.605 s
it released without a hold and carried only 0.20 N. The
Cartesian target asked for 17 mm above its support reference
at release, but the rate-limited joint target lost 26 mm of
that body-Z lift. Its measured peak was 0.968 mm. At
37.105 s the liftoff gate held for 40 ms. At authorized
release the toe still carried 1.73 N and the target was
4.92 mm below its support reference. The feasibility check
estimated only 131 ms left, against 320 ms for its shortest
candidate. It peaked at 0.036 mm. The next tests are a
lift-first allocation of the available joint motion for the
first exchange and a feasible slot reserved before commitment
or during the hold for the second.

The ground-relative trial finished the reference and first
perturbed route. The new transfer did not arm on either,
and all 12,000 physics samples on each matched the earlier
records byte for byte. This candidate stays experimental
pending wider active-trigger coverage and the remaining
rear-left exchanges. The original controller sources and
server binary were restored and eight focused controller,
swing, reach and support tests passed. Captures, trial
patches and score scripts are in
/home/volly/pico/hexapod-evidence/wave-front-left-support-20261112.HqE09I.


## Resolve the two remaining rear-left swings (2026-11-12)

The comparison starts from the completed front-left transfer
route. Rear-left cleared 0.968 mm at 35.605 s, with no stance
hold, and 0.036 mm at 37.105 s, after a 40 ms hold. The first
foot did leave contact and reached 1.343 mm over the whole
flight. The 1 mm gate is measured in the middle half of the
scheduled swing. The second peaked below 0.1 mm across the
entire flight.

### Fixed-world lift and the available slot

A test-only path held the issued toe's world XY through the
rise, aimed for 12 mm above the observed ground and shortened
the landing. The command only started after the existing
support gate authorized swing. The first path required 363 ms
against an estimated 327 ms. Its middle-half peak fell to
0.154 mm. In the same run the next rear-left hold disappeared
and that swing cleared 8.60 mm on the ordinary path. The
downstream change makes an unconditional second override
unsafe to infer from the original timestamp.

The isolated late path required 342 ms against 131 ms
available. Its support margin was positive, but its request
exceeded the existing local slot extension bound. The late
path with and without the request produced the same rear-left
peak of 0.123 mm and both finished at 35/40. The combined
trial got a reservation after the first path shifted the
gait, but the rolling support check cancelled it at 155 ms.
Both of its targeted swings missed. The largest count in
this comparison was 37/39, below the 38/40 control.

### Shorter joint path and release preparation

Allowing horizontal toe motion during lift produced a late
candidate requiring 210 ms. The scheduler granted its slot
and withdrew it after 110 ms when the rolling support
margin became negative. The foot peaked at 0.074 mm in the
scored interval. The early path found a feasible candidate
90 ms into the swing and peaked at 0.496 mm. That run
completed at 38/39 with 90.58% reverse collection. Its
following rear-left swing cleared 10.48 mm without a hold.
The late-only and combined joint-path variants stopped
on invalid fusion height and velocity samples.

A fixed-command replay matched the captured state through
37.500 s with no command edits. Replacing the ascent with
three different femur/tibia pulses, beginning at authorized
release, left both swings below 1 mm. The next replay
preserved the original swing and prepared the joint target
75 ms before release. Before release it bounded added lift
to 1 mm below the plane and throughout it kept the existing
4 rad/s command bound and all other legs' wire fields.

| Preparation in matched replay | Early rear-left peak | Late rear-left peak |
| --- | ---: | ---: |
| Captured control | 0.968 mm | 0.036 mm |
| Femur only | 7.694 mm | 0.635 mm |
| Tibia only | 4.068 mm | 0.934 mm |
| Femur and tibia | 10.303 mm | 1.226 mm |

The columns show independently modified windows. The early
pair stayed above 1 mm for 95 ms in the original scored
window. The late pair did so for 5 ms, leaving little
margin. The matched late trace also showed the right-middle
receiving foot still 4.2 mm off the ground at rear-left's
scheduled liftoff. Right-middle took load 35 ms later.
That contact arrived 5 ms before the gate authorized
rear-left to leave. Bring the receiver down before spending
more of the outgoing foot's swing budget.

An ablation preserved the same offset and started it only
at liftoff. The early swing still reached 8.404 mm, so
preserving the planned trajectory while adding lift
explains much of its replay gain. The late swing fell
from 1.226 mm with preparation to 0.124 mm without it.

### Full route with early preparation only

The live trial applied the early femur/tibia preparation
after other stance target layers and retained the nominal
swing. The early rear-left peak reached 22.80 mm. Right-middle
took normal load at 37.100 s instead of 37.140 s on the next
cycle. Rear-left's 40 ms hold disappeared and the later swing
cleared 10.78 mm with its ordinary swing plan.

| Longer perturbation | Early rear-left | Late rear-left | Reverse clearance | Reverse collection | Full route |
| --- | ---: | ---: | ---: | ---: | --- |
| Front-left transfer control | 0.97 mm | 0.04 mm | 38/40 | 85.35% | Complete |
| Early preparation only | 22.80 mm | 10.78 mm | 39/39 | 89.80% | Complete |
| Early and late preparation | 22.80 mm | 12.59 mm | 38/39 | 91.53% | Complete |
| Earlier right-middle descent alone | 0.97 mm | 0.12 mm | 32/36 before stop | 84.81% before stop | Stopped |
| Early preparation and earlier right-middle descent | 22.80 mm | 11.35 mm | 35/35 before stop | 85.13% before stop | Stopped |

Both descent variants stopped on invalid fusion height
and velocity. Preparing both rear-left swings moved a
later rear-left peak below 1 mm. Early-only passed the
normal reverse score, and its largest plane penetration
across the route was 1.31 mm. The early-only change moved
the last reverse middle-left swing across the scoring
window's 39 s boundary. Counting that swing through
touchdown exposed a new miss: 0.01 mm at 38.855-39.130 s
versus 11.79 mm in the control. Selecting swings by their
start within reverse and following them through touchdown
gave 39/40 for early preparation versus 39/41 for the
control. Both rear-left events cleared and one new miss
remained.

An exact repeat matched all 12,000 physics samples. At full
amplitude the reference completed and stayed at 38/38 in
the standard window. The first perturbation completed but
fell from 38/38 to 37/40 and from 89.19% to 85.29% reverse
collection. The early preparation is a local causal result.
The same fixed trigger and amplitude are unsuitable as a
general rule.

### Scope and amplitude

Scaling early preparation to 50%, 70% and 85% still cleared
both rear-left events. The 50% run stopped on invalid
fusion height and velocity. The 70% and 85% runs completed
at 37/39 and cleared the boundary-crossing middle-left
swing by 5.89 mm and 6.09 mm, respectively. Both brought
back the later front-left miss and introduced a right-middle
miss. Neither reached the control's reverse collection.
The earlier front-right extension no longer ran after
early rear-left preparation, so the existing experimental
front-left and late rear-left preparation triggers did not
arm. That dependency cannot establish the later foot's
readiness on a changed route.

On the full-amplitude early-only route the boundary-crossing
middle-left swing was authorized without a hold. At release
it carried 0.55 N, but its target was 22.2 mm below its
observed support height. Its nominal joint travel estimate
was 371 ms against 261 ms available. Test relief of the
stance target on this foot separately from the established
early rear-left correction.

### Middle-left at the direction change

Three matched preparations for middle-left began 75 ms
before its authorized release. All finished with 12,000
physics samples and only healthy or recovered solver
states. All preserved both rear-left gains. Middle-left
still peaked below 0.05 mm in every trial.

At full middle-left amplitude the world target at release
rose from 22.2 mm below the observed support height to
13.4 mm below it. Measured body-frame toe Z rose by about
18 mm over the first 165 ms, but the actual sphere stayed
at the plane. Chassis height fell by 4.9 mm over the same
interval. The body-frame lift therefore does not establish
world clearance. The next test should trace the rotation
and height terms separately and test how the incoming
supports carry the body across the direction change.

The early-only result is reproducible for the two named
rear-left misses. It remains a test-local correction
because it moves a miss to middle-left and regresses the
first perturbed route. The production controller sources
and binary were restored byte for byte. Eight focused
controller and swing tests passed. The captures, patches
and scripts are in
/home/volly/pico/hexapod-evidence/wave-rear-left-two-misses-20261112.Zf962g.







## Middle-left support through the reverse-to-strafe transition (2026-11-12)

The live datagram captures reproduced all 12,000 physical
samples for both the early rear-left preparation control
and the additional middle-left preparation. Use the measured
joint angles and the same captured chassis pose for every
toe-height term. Relative to the last stance tick, the
165 ms sample after release decomposes as follows.

| Physical-height term | Early preparation control | With middle-left preparation |
| --- | ---: | ---: |
| Measured joint motion, projected using release attitude | +15.00 mm | +18.50 mm |
| Chassis height change | -3.81 mm | -5.07 mm |
| Chassis roll contribution | -10.39 mm | -12.71 mm |
| Chassis pitch contribution | -0.18 mm | -0.10 mm |
| Physical sphere clearance at that sample | -0.039 mm | -0.017 mm |

The unprepared middle-left command was still 4.86 mm below
the plane at the 130 ms sample, after the directional joint
slew. At that time both femur and tibia were at the 4 rad/s
command bound in opposing vertical directions. The measured
foot was rising relative to the body, while its world
position stayed at the plane. Front-right was airborne
at release and first took load 75 ms later.

An exact fixed-command replay reproduced the capture.
Individually adding 3 mm of stance depth on rear-left,
front-left, middle-right or front-right, and adding 3 mm
to both same-side supports, left physical clearance below
0.06 mm. Pausing the tibia through initial ascent, preparing
the femur, and combining both actions each failed in
isolation. The combined outgoing preparation and pause
reduced the mean middle-half normal load from 0.52 to
0.10 N, but chassis height then fell 8.88 mm during the
swing. The toe still peaked at 0.10 mm.

### Pair swing preparation with right-middle support

Applying 6 mm of extra right-middle stance depth by
itself reduced chassis height loss to 1.23 mm. The foot
still peaked at 0.025 mm. Pairing that support change with
the outgoing femur preparation and an 80 ms tibia pause
cleared 4.59 mm, with 55 ms above 1 mm. The same paired
test at 4.5 mm cleared 1.94 mm for 35 ms. The 4.5 mm
request had no exact-IK reach clips. The 6 mm request
was clipped on 49 of 73 affected support samples. The
deeper paired trial still lost 4.24 mm of chassis height,
close to the unmodified replay's 4.18 mm loss. Mean
middle-left load in its scored window fell to 0.005 N.
Its +16.54 mm joint-motion contribution at 165 ms lost
2.90 mm to chassis height and 8.31 mm to roll. The
actual sphere stood 4.15 mm above the plane at that sample.

Pairing the same outgoing path with deeper front-left or
both same-side supports stayed below 0.19 mm. Relieving
front-right in the same-side test reached only 0.50 mm.
The receiving leg and the timing of weight transfer matter
for the result.

### Live check through the gait change

The live trial bounded the outgoing femur and tibia
commands by the same joint slew and left the safety
checks downstream. Right-middle realized 5.02 mm of
additional depth at middle-left release and 5.14 mm
100 ms later. The usual reach projection, keeping the
same horizontal position and 4 mm inset, realized only
0.19 and 0.35 mm at those two instants.

| Live longer route | Middle-left peak | Completed reverse swings, including transition | Reverse collection |
| --- | ---: | ---: | ---: |
| Early rear-left preparation control | 0.013 mm | 39/40 | 89.80% |
| Outgoing preparation and right-middle support | 5.462 mm | 40/40 | 90.18% |
| Right-middle support alone | 0.022 mm | 39/40 | 89.76% |
| Outgoing preparation alone | 0.091 mm | 39/40 | 90.46% |
| Combined with fixed-XY 4 mm reach inset | 0.044 mm | 39/40 | 90.44% |

All four variants finished 12,000 samples. The clearing
trial had no held or unsupported solver samples, kept
worst penetration below 1 mm and cleared the first
right-rear swing in strafe by 1.33 mm. Both following
walking segments had no clearance misses. Three earlier
startup misses were identical to the control. The
ordinary window-only score remained 39/39 because it
ends before middle-left touches down.

The paired trial that cleared used exact IK inside
the physical reach boundary. The following screen
keeps the 4 mm planning inset and searches for the
minimum inward support adjustment that preserves depth.

The successful live pair was repeated. All 12,000 physics
samples matched byte for byte.

| Reach-inset trial | Realized depth at release | Horizontal adjustment at release | Middle-left peak |
| --- | ---: | ---: | ---: |
| 6 mm requested, at most 12 mm inward | 6.00 mm | 8.58 mm | 0.05 mm |
| 4.5 mm requested, at most 12 mm inward | 4.50 mm | 6.34 mm | 0.19 mm |
| 6 mm requested, at most 18 mm inward | 6.00 mm | 8.58 mm | 0.08 mm |

All three preserved the existing reach inset and completed
the route. They reached the requested support depth and
still missed middle-left. Moving the loaded toe changes
the exchange even at the same commanded depth.

The fixed-command screen then moved right-middle 6–12 mm
inward during its preceding swing, retained that offset
during stance and paired it with the outgoing correction.
The requests passed exact IK, but physical middle-left
clearance remained below 0.35 mm. Repeating the 6 and
9 mm cases using the exact configured hip offset gave
0.085 mm and 0.231 mm. Chassis height loss in the
combined trials reached 8–9 mm. An inward landing
by itself does not provide the support observed in the
successful fixed-XY pair.

The successful live pair remains test-local. Next, vary
the timing of the WAVE-to-TRIPOD exchange or the body
demand around the existing contact point. Require the
support prediction to use the final feasible commands
and check the result through touchdown and the next
stance. Avoid selecting a correction from target depth
alone. The production sources and server binary were
restored byte for byte. Eight focused tests passed.
The captures, replay scripts and live patches are in
/home/volly/pico/hexapod-evidence/wave-middle-left-transition-20261112.Fvjxj3.






## Schedule the gait change before the direction change (2026-11-13)

The control repeated all 12,000 physics samples of the
prior early rear-left preparation route. Middle-left
started its last WAVE swing at 38.855 s, 145 ms before
the input changed from reverse WAVE to strafe TRIPOD.
The experiments kept the two rear-left improvements and
omitted the special middle-left and right-middle pair.

Delaying gait, demand, or both by 250 ms left the original
0.013 mm peak unchanged. Changing gait first at 39 s and
holding reverse demand stopped on invalid fusion height
and velocity. Changing demand first or delaying both
added one or two misses to the following segment.
Blending the demand over 200 or 350 ms from the original
event left middle-left at 0.013 mm. Reducing reverse speed
gradually to 60% or 80% from 38.740 s lifted the peak
only to 0.030 or 0.034 mm. All four blend and easing
variants finished and cleared the following segment.

Starting TRIPOD earlier, while retaining the original
reverse velocity and yaw pose until 39 s, changed the
result. The table scores every swing begun in each
segment through touchdown. The 70% progress gate and
1 mm clearance threshold are unchanged.

| Start TRIPOD before strafe | Middle-left peak | Reverse swings | Strafe swings | Reverse / strafe collection | Full route |
| --- | ---: | ---: | ---: | ---: | --- |
| 0 ms | 0.013 mm | 39/40 | 52/52 | 89.80% / 97.08% | Complete |
| 100 ms | 1.186 mm | 40/40 | 52/52 | 89.81% / 99.86% | Complete |
| 200 ms | 3.789 mm | 41/41 | 51/51 | 90.03% / 96.07% | Complete |
| 350 ms | 2.041 mm | 41/41 | Stopped before a complete swing | 90.18% / incomplete | Stopped |
| 500 ms | Incomplete | 38/38 completed before stop | Stopped before a complete swing | 91.04% / incomplete | Stopped |

The 350 and 500 ms runs stopped on invalid fusion height
and velocity. The 200 ms run began middle-left's swing
10 ms earlier, retained it across the transition until
39.200 s, and cleared the next right-rear swing by
17.93 mm. That next swing began during the gait blend,
before the change to strafe demand.

The 200 ms case repeated with all 12,000 physics records
matching. The same fixed advance failed the reference:
middle-left fell from 1.415 to 0.837 mm and the route
stopped at 39.710 s on invalid fusion height and velocity.
On the first perturbation it added one right-rear miss
while all 51 strafe swings cleared. The 100 and 150 ms
variants completed the reference and first perturbation,
but each added a reverse miss on both. The 150 ms advance
also missed middle-left on the longer perturbation.

Four body-setpoint screens began 130 ms before the
middle-left release. They used a temporary roll of
+0.030 or -0.030 rad, a 5 mm height increase, and
negative roll with the height increase. All completed.
Their middle-left peaks ranged from -0.006 to 0.025 mm.
Those setpoint changes alone do not substitute for a
feasible contact exchange.

The measured phase identifies what each fixed advance
would interrupt. At the 200 ms preview point the longer
route had front-right in late flight and middle-left
nearing liftoff. On the reference, the next release was
farther away and the measured margin excluding middle-left
was negative. On the first perturbation, middle-left
was already in flight. The next comparison uses measured
contact, support and time to those events to admit or
defer the early transition.

### Measured support and physical timing

The preview let the gait advance only when one foot was
near touchdown, the next foot was 25 to 75 ms from
liftoff, and the measured exclusion margin met the
existing slot check. It refused all three advances.
The longer route fit both timing checks at 51.9 ms
until liftoff and 70.3 ms until the nominal end of
the other swing, but the measured exclusion margin
was -9.3 mm. Its physical sphere locations gave about
6 mm of clearance from the projected chassis position
to the contact hull before applying any safety margin.
The reference and first perturbation already failed the
timing checks. The deferred routes all completed, but
the longer case still missed middle-left at 0.013 mm.
The reference had 40/40 reverse and 49/49 strafe swings.
The first perturbation kept its three pre-existing
reverse misses and cleared all 51 strafe swings.

The passing 200 ms trial changed the elapsed flight and
load history. Middle-left first exceeded 1 mm at 39.105 s,
260 ms after its swing began. Its full-flight peak was
6.565 mm at phase 0.864. The 3.789 mm scored peak falls
in the middle half of the blended phase, so that result
coexists with substantial drag before liftoff. Front-right
first carried load at 39.060 s versus 38.930 s in the
control. The earlier gait switch delayed that touchdown;
it did not solve the case by adding early support.

A fixed time advance remains unsuitable for promotion.
Use the preview as evidence of the marginal support
geometry, and check actual lift and touchdown by elapsed
time alongside the existing phase score. An online
controller only receives the new request when it arrives.
A planned route can give advance notice. In either case,
the next design should keep current flight and stance
ownership while evaluating the next contact set, then
give the outgoing leg a feasible lift once that set is
observed. Do not infer readiness from the blended phase
or loosen the exclusion margin to reproduce this one run.

The trial sources and server binary were restored byte
for byte. Nine focused tests passed. The scenarios, scores
and temporary controller patches are in
/home/volly/pico/hexapod-evidence/wave-transition-demand-20261113.rliOKO.



## Own the current swing across a gait request (2026-11-13)

A test-local WAVE-to-TRIPOD handoff kept the prior
per-leg swing clock until measured contact returned.
While that foot was pending, other legs stayed in stance.
We compared advancing the scheduler internally against
delaying its commit, and a late descent to a world point.
The first screen enrolled only legs without fused contact.
On the longer route it enrolled none, and all four modes
matched the original 12,000 physics samples. Middle-left
was in swing kinematics at the request, with fused
ConfirmedStance and normal load. The entire swing had
no sample with both no manifold contact and zero normal
impulse. It had dragged rather than completed a flight.

On the reference route the screen enrolled front-right.
Keeping WAVE scheduled until two confirmed contact samples
held the transfer for 50 ms. The route finished and all
39 reverse and 50 strafe swings cleared. Adding a late
descent and retaining the prior posture moved one miss
into strafe. When offered the failed 200 ms early request
on the reference route, the same descent variant waited
240 ms for front-right and completed 39/39 reverse and
53/53 strafe. It also moved the effective transition later
than the original request. On the longer perturbation,
the early request followed by a touchdown wait cleared
the preceding front-right flight and left middle-left
at 0.014 to 0.024 mm. It gave up the benefit of the
earlier overlapping exchange.

### Distinguish a missed lift from touchdown

A second trial enrolled every leg still receiving swing
kinematics at the request. It recorded observed loss of
contact and reported a separate missed lift when the
contact persisted into the touchdown window. The longer
route resolved middle-left after 30 ms with no lift
observed. The reference held two legs and completed the
handoff after 220 ms, with one confirmed lift and one
missed lift. On the first perturbation the right-rear
swing settled after 225 ms. The next planned release
waited another 45 ms while its measured exclusion margin
changed from -43.09 to +61.82 mm.

| Contact-history variant | Reverse swings | Strafe swings |
| --- | ---: | ---: |
| Longer control | 39/40 | 52/52 |
| Longer, keep the existing scheduler advancing | 39/40 | 52/52 |
| Longer, delay scheduler and guard subsequent release | 39/40 | 51/52 |
| Reference, delay scheduler and guard subsequent release | 39/40 | 49/49 |
| First perturbation, delay scheduler and guard subsequent release | 38/41 | 50/51 |

All six contact-history routes completed 12,000 samples.
The new support check is useful evidence for when to hold
a release. The phase remap and extra waiting also changed
the following swing geometry. Preserving a swing through
touchdown should include its stance reference as well as
its clock.


### Preserve the measured stance point during handoff

The anchored screen captured the measured world XY of each
planted foot, updated that reference when a flying foot
landed, and eased back to the ordinary stance target after
the handoff. The existing vertical command was retained.
The final target still passed IK and the usual downstream
joint-rate and runtime safety checks.

| Anchored screen | Reverse swings | Strafe swings | Reverse / strafe collection |
| --- | ---: | ---: | ---: |
| Longer | 39/40 | 52/52 | 89.80% / 97.27% |
| Reference | 39/40 | 49/49 | 91.47% / 95.11% |
| First perturbation | 38/41 | 51/51 | 85.29% / 97.00% |
| Longer, request TRIPOD 200 ms early | 39/40 | 52/52 | 89.72% / 98.01% |

All four completed. The maximum observed plane penetration
was 1.97 mm, and there were no held or unsupported solver
samples. Anchoring removed the new strafe misses introduced
by delaying the scheduler. The reference still gained a
middle-left reverse miss and the longer route still missed
middle-left. The earlier request plus anchoring lost the
41/41 result of the unguarded early change.

With the ordinary scheduler advancing behind the ownership
overlay, the reference reached the 300 ms wait limit.
The early request on the longer route settled front-right,
then stopped on invalid fusion height and velocity at
39.305 s. A completed touchdown is one prerequisite for the
next exchange. It leaves the next stance's joint starting
state and support feasibility to be checked.

The trials remapped the old clock through the existing
gait representation and retained the prior body intent
in some variants. The body planner could still recompute
the swing geometry. For a true per-leg handoff, retain
the feasible path and its elapsed clock together, and
carry the touchdown point into stance. The late transition
also needs an explicit outcome for a swing that never
unloads. The longer route already has that condition
before the new request. Its next test should start with
right-middle/front-right support and middle-left's lift
feasibility in the old WAVE schedule.

The experiments stay test-local. The original controller
sources and server binary were restored byte for byte.
Nine focused tests passed. The variants and their
complete-swing and elapsed-flight scores are in
/home/volly/pico/hexapod-evidence/wave-flight-ownership-20261113.oLTDiw.



## Prepare the outgoing lift in the old gait (2026-11-13)

The new comparison begins 125 ms before the recorded
middle-left release in reverse WAVE. It combines outgoing
femur/tibia preparation and extra right-middle stance
depth. The gait request remains at 39 s. An optional
handoff keeps the released leg's landing target on its
elapsed flight clock and eases measured touchdown XY
into stance. The existing joint-rate and safety limits
stay in the command path.

| Longer-route comparison | Middle-left scored peak | Time above 1 mm | Reverse swings | Strafe swings |
| --- | ---: | ---: | ---: | ---: |
| Control | 0.013 mm | 0 ms | 39/40 | 52/52 |
| Paired correction until gait change | 5.462 mm | 125 ms | 40/40 | 52/52 |
| Continue the pair through the change | 5.149 mm | 185 ms | 40/40 | 52/52 |
| Continue the pair, own landing and anchor touchdown | 4.968 mm | 125 ms | 40/40 | 52/52 |
| Own landing and retain fixed-XY 4 mm reach inset | 0.044 mm | 0 ms | 39/40 | 52/52 |

With owned landing, middle-left physically unloaded
60 ms after its scheduled swing started. It crossed
1 mm at 38.980 s, before the direction change, and
made loaded contact at 39.115 s. The controller's
confirmed touchdown followed at about 39.130 s.
The first right-rear strafe swing cleared 2.245 mm
after a 25 ms stance hold. Reverse and strafe
collection were 90.18% and 96.61%. All five runs
completed and had only healthy or recovered solver
samples. The largest penetration in the successful
owned-landing run was 1.18 mm.

The fixed preparation time still regressed the
comparison routes. On the reference it made the
middle-left reverse swing peak at 0.717 mm. On the
first perturbation it added a right-rear miss near
the transition. The first timestamp-free trigger
never armed. Its touchdown-before-release requirement
was incompatible with the WAVE schedule: the swing
span is 0.18 of a cycle and adjacent phases differ
by one sixth. The nominal overlap is part of the
gait. The next comparison measures that overlap
explicitly, alongside the outgoing joint target gap
and the measured state of the receiving foot.

### Start preparation from measured overlap

The state trigger admitted the nominal 0 to 40 ms overlap
between front-right's swing and middle-left's next release.
It looked 75 to 150 ms ahead and required observed support on
right-middle and middle-left, front-right within 0.5 to 8 mm
of the flat plane, and at least 16 mm upward error between
middle-left's issued target and measured toe. The ordinary
support exclusion check still authorized actual liftoff.

| Overlap screen | Reverse swings | Strafe swings | Reverse / strafe collection |
| --- | ---: | ---: | ---: |
| Longer control | 39/40 | 52/52 | 89.80% / 97.08% |
| Longer, overlap and exact IK | 40/40 | 52/52 | 90.14% / 96.56% |
| Longer, prepare before exclusion becomes safe | 40/40 | 52/52 | 90.18% / 96.59% |
| Longer, overlap with fixed-XY 4 mm reach inset | 39/40 | 52/52 | 90.42% / 98.78% |
| Reference, overlap and exact IK | 40/40 | 49/49 | 91.54% / 97.12% |
| First perturbation, overlap and exact IK | 38/41 | 51/51 | 85.29% / 96.96% |
| Longer, omit receiving-foot height check | 38/41 | 51/51 | 86.31% / 96.61% |

The exact-IK trigger repeated all 12,000 physics samples
byte for byte on each of the three routes. It preserved the
reference's clearance counts and did not arm on the first
perturbation, which matched its own control byte for byte.
The three existing reverse misses on that route and three
walk-entry misses on each route remain. In the reference,
middle-left still lifted after the gait change. In the
longer run it rose above 1 mm at 38.980 s, peaked at 4.129 mm,
and spent 120 ms above 1 mm. It made loaded contact at 39.105 s.
The following right-rear swing cleared by 10.29 mm in the
scored portion. All six overlap routes completed with zero
held or unsupported samples. The largest penetration was
1.29 mm.

Right-middle was already load-bearing. From 50 to 95 ms after
middle-left release it carried 6.65 N on average with exact
IK, versus 5.11 N with the reach inset. Middle-left load fell
to 0.055 N versus 0.151 N, and the body lost 0.70 mm versus
1.74 mm of height in that window. Right-middle's planar toe
displacement was 0.12 mm in the clearing run. Front-right
was still unloaded during that interval. The experiment
identifies sustained load on the already planted foot as
part of the lift, even before the next foot lands.

The thresholds and leg sequence were selected from the saved
routes. The exact-IK experiment can spend the right-middle
planning reserve and uses the flat simulation plane. It
remains a test-local result.

### Try the measured stance point inside the reach reserve

At trigger time the nominal right-middle target was at the
4 mm inset boundary. Measured FK still had 3.56 mm of
reserve beyond that inset. At the trigger pose, a 6 mm
body-vertical extension would require 9.59 mm of radial
inward motion from the planner target, or 2.77 mm from
the measured toe. This is a geometric comparison at one
pose, before considering the servo response and load.

The next screen retained the same lift trigger and rate
limits. It blended right-middle toward the measured
world XY captured at the trigger while preserving the
4 mm inset. One run kept the previous vertical request;
the other used the captured toe height with 2 mm preload.

| Longer route | Commanded extra depth near release / +100 ms | Right-middle load 50 to 95 ms after release | Middle-left scored peak | Reverse / strafe swings |
| --- | ---: | ---: | ---: | ---: |
| Exact-IK control | 5.00 / 5.11 mm | 6.65 N | 4.083 mm | 40/40 / 52/52 |
| Inset, nominal XY | 0.18 / 0.32 mm | 5.11 N | 0.043 mm | 39/40 / 52/52 |
| Inset, measured XY and nominal vertical request | 5.23 / 6.00 mm | 4.52 N | 0.077 mm | 39/40 / 51/52 |
| Inset, measured XY and height with preload | 0.97 / 3.70 mm | 2.13 N | 0.272 mm | 39/40 / 51/52 |

The depth samples are at the forecast release tick and
100 ms later. The actual release came 10 ms after that
forecast. Both control runs reproduced their prior
12,000 samples. Both measured-anchor runs completed
with no held or unsupported samples and kept
penetration below 1.03 mm. Both added a right-rear
strafe miss. In the measured-XY run, the chassis lost
2.43 mm during the 50 to 95 ms window despite the
restored depth. Front-right carried 2.37 N in that
window, versus zero in the exact-IK run. The new
target changed how the supports shared the load.

Keep the experiment local. The next planner change
should reserve enough reachable travel on the continuing
foot over the entire exchange, from body motion and
touchdown placement before that foot takes load.
Validate actual load transfer, toe displacement,
elapsed clearance and the next release together.
Commanded depth alone is an insufficient acceptance
criterion. The production sources were restored, the
server rebuilt and all nine focused tests passed.

The traces, runtime patches, repeat comparisons and
contact-window measurements are in
/home/volly/pico/hexapod-evidence/wave-owned-lift-20261113.TydL2i.


## Forecast reach from touchdown through the exchange (2026-11-13)

Right-middle first took load at 38.485 s on the longer route.
The planner had 1.58 mm beyond the 4 mm inset then, and
reached the inset boundary by 38.600 s. The measured toe
moved only 0.22 mm in the plane over that interval. Its
measured reserve declined from 7.96 mm at contact to 3.72 mm
at the 38.855 s middle-left release. The stance was already
losing useful command travel while its contact stayed put.

A matched screen eased a horizontal body-target offset
toward right-middle starting around touchdown, or moved
right-middle's late swing target inward before touchdown.
The combined case used both offsets. All requests passed
through the 4 mm inset and the existing joint-rate clamp.
Both controls reproduced their earlier 12,000 physics records.

| Longer-route screen | Reverse swings completed and cleared | Outcome |
| --- | ---: | --- |
| Exact-IK control | 40/40 | Complete, 52/52 strafe |
| 4 mm inset control | 39/40 | Complete, 52/52 strafe |
| 6 mm body-target shift | 38/38 before stop | Stopped at 38.715 s |
| 9 mm body-target shift | 38/38 before stop | Stopped at 38.680 s |
| 7 mm inward landing target | 38/39 before stop | Stopped at 40.210 s |
| 5 mm body shift and 5 mm inward landing | 39/41 before stop | Stopped at 39.470 s |

All four offsets stopped on invalid fusion height and
velocity. The completion was available at the requested
timestamp in each case. No held or unsupported solver sample
preceded any stop. The body-only shifts stopped before
middle-left's original release, and the paired shift added
a rear-left miss as well as missing middle-left. These
prescribed offsets stay out of the controller.

The opt-in exchange preview now checks issued-to-target
joint travel against scheduled touchdown. Its previous
release deadline allowed a target that needed 40 ms with
only 30 ms left before touchdown. A shared landing candidate
also needs the 4 mm inset at the sampled poses from touchdown
to the last forecast release. Continuing supports report
their minimum sampled margin from the current pose. The
preview still reports the exact-IK margin at the release
itself. Neither diagnostic changes the live contact or
liftoff decision.

The revised preview reported a right-middle deficit of
1.96 mm against the inset about 250 ms before the actual
release, while the exact-IK release forecast still had
2.04 mm to the geometric boundary. With just 81 ms left
in its forecast, it reported 3.25 mm inside the inset.
The forecast is a rolling signal from measured motion.
Use the early deficit as evidence that a change may be
needed. A later positive margin does not establish
tracking or load capacity. The inset control repeated all
12,000 physics records after the preview change. Nine
focused tests passed, including the new touchdown and
intermediate-reach cases.

### Change the motion request through the existing governor

The next screen kept the 4 mm inset and routed changes
through the normal motion input. On the longer route,
a small lateral component, a 25% reverse slowdown, and
a 15% slowdown combined with a lateral component each
left middle-left below 0.08 mm. All four routes completed.
The slowdown alone also added a first-strafe right-rear
miss. Easing the requested yaw pose from -0.30 to
-0.18 rad over 360 ms from 38.360 s gave the strongest
result. The requested yaw rate was zero in both cases.

| Motion-input screen | Reverse swings | Strafe swings | Reverse / strafe collection |
| --- | ---: | ---: | ---: |
| Longer, original request with inset | 39/40 | 52/52 | 90.42% / 98.78% |
| Longer, eased yaw and paired lift with inset | 40/40 | 52/52 | 90.21% / 98.07% |
| Longer, eased yaw alone | 39/40 | 52/52 | 89.98% / 97.51% |
| Reference, eased yaw and paired lift with inset | 39/39 | 53/53 | 91.30% / 96.67% |
| First perturbation, eased yaw and paired lift with inset | 39/41 | 51/51 | 85.57% / 97.45% |

The longer route moved middle-left's scheduled release
50 ms later to 38.905 s. Right-middle supported 7.00 N
on average in the first 45 ms and 6.04 N at 50 to 95 ms,
versus 6.45 N and 5.11 N in the inset control aligned
to its own release. Middle-left lost physical contact
at 38.965 s and first exceeded 1 mm at 39.105 s. Its
scored peak was 2.20 mm, with a 9.85 mm full-flight peak
and 150 ms above 1 mm. Loaded contact returned at
39.260 s. The first strafe right-rear swing cleared
15.63 mm in its scored window. Yaw alone left middle-left
at 0.067 mm.

The reference retained zero reverse and strafe misses
while its schedule moved one swing out of reverse.
The first perturbation had two reverse misses versus
three in its original control. It gained a later
right-rear miss at 0.972 mm and cleared the earlier
right-rear and right-middle misses. All seven motion
runs completed with zero held or unsupported solver
samples and peak penetration at most 1.68 mm.

The yaw ramp remains a fixture input. It changes the
requested heading pose and still achieves useful lift
after the original handoff. Use its load and clearance
history to test a coordinated demand and stance plan.
That plan needs to retain the requested heading over
time and avoid shifting the miss to the next release.

### Separate the gait, yaw pose and translation changes

Starting the reverse yaw ramp 120 ms earlier still
cleared 40/40 reverse and 52/52 strafe swings. Middle-left
first exceeded 1 mm at 39.115 s. Keeping the ramp and
delaying the full gait and demand change to 39.160 s
left the foot below 0.74 mm throughout its old-gait swing.

The following trials kept the earlier yaw preparation
and delayed selected parts of the 39 s request until
39.160 s. The scores still use the original route windows.

| Longer route, input applied at 39 s | Middle-left scored / full-flight peak | First above 1 mm | Reverse / strafe swings |
| --- | ---: | ---: | ---: |
| Gait, yaw pose and translation | 2.195 / 9.846 mm | 39.105 s | 40/40 / 52/52 |
| Gait only | 0.636 / 2.686 mm | 39.135 s | 39/40 / 52/52 |
| Yaw pose and strafe translation, old gait | 0.110 / 3.135 mm | 39.105 s | 39/40 / 52/52 |
| Gait and strafe translation, old yaw pose | 0.151 / 3.301 mm | 39.185 s | 39/40 / 52/52 |
| Yaw pose only | 0.863 / 5.530 mm | 39.085 s | 39/40 / 48/49 |
| Full request deferred | 0.122 / 0.733 mm | No sample | 39/40 / 48/49 |

All six timing variants completed 12,000 steps with zero
held or unsupported samples. Maximum penetration was
1.03 mm. The splits reproduced the same trace through
39.000 s. The full request and all splits lost manifold
and normal impulse at 38.965 s, with the toe still within
0.04 mm of the plane. The experimental controller accepted
a new touchdown at the first tick carrying the 39 s request.
On the full request, the first useful lift came 105 ms
after the handoff and the following loaded contact was at
39.260 s. The controller's early touchdown event therefore
cannot serve as the end of that physical flight. The next
comparison distinguishes sustained touchdown from the
brief return of contact at floor height.

### Qualify the experimental touchdown against observed clearance

The trial compared two consecutive raw and fused contact
samples, with and without requiring earlier measured toe
clearance above 1 mm. It used simulated joint feedback and
the flat test plane. Contact still participated in the
existing live safety checks. Only the trial's ownership
and touchdown anchor used the new condition.

| Longer route | Middle-left scored / full-flight peak | First above 1 mm | Reverse / strafe swings |
| --- | ---: | ---: | ---: |
| Original demand and two contact samples | 0.043 / 0.043 mm | No sample | 39/40 / 52/52 |
| Original demand, clearance then two contact samples | 0.043 / 0.125 mm | No sample | 39/40 / 51/52 |
| Eased yaw and two contact samples | 2.104 / 9.760 mm | 39.105 s | 40/40 / 52/52 |
| Eased yaw, clearance then two contact samples | 1.487 / 1.487 mm | 39.100 s | 40/40 / 52/52 |

In the last trial the experimental touchdown moved
from the handoff tick to 39.230 s. Physical load first
returned at 39.160 s, after 45 ms above 1 mm. The route
repeated byte for byte across all 12,000 physics records.
The reference completed 39/39 reverse and 53/53 strafe.
The first perturbation completed 39/41 reverse and
51/51 strafe, retaining the late right-rear miss
introduced by the yaw ramp. On the original demand,
requiring clearance shifted one miss into strafe and
left middle-left dragging. Every touchdown trial finished
with zero held or unsupported samples. The largest plane
penetration was 1.29 mm.

Keep the forecast change and its regression tests. The
yaw and touchdown variants remain experimental. Resolve
a missed lift separately from touchdown after measurable
flight, and let the support gate continue to account for
the real contact during either outcome. The next
controller candidate needs a reachable ascent with the
original motion request and a bounded missed-lift path
that protects the next release.

Traces, temporary patches, scenarios and scores are in
/home/volly/pico/hexapod-evidence/wave-support-body-reserve-20261113.rDqtVP.


## Test the original motion request through missed lift and recovery (2026-11-13)

All comparisons retained the original reverse yaw pose,
the 39 s strafe request, the 4 mm reach inset and the
existing final servo slew. The inset control with
clearance-before-touchdown reproduced all 12,000 physics
samples from the previous batch. At 38.855 s the nominal
middle-left path required 399 ms of joint travel in its
258 ms slot. The shortest candidate with the existing
smooth joint fit needed 459 ms. A command sent at
release is already too late for that complete path.

Three test-local ascent variants used the measured toe
at release as a world reference. They tried fixed
world XY, fixed world XY with 40 ms of measured-body
projection, and a vertical-only correction retaining
nominal XY. Each used the same inset and servo slew.
A separate recovery test classified missed lift after
130 ms without clearance when contact was confirmed,
then blended the measured XY toward stance over 75 ms.

| Longer route | Middle-left scored peak | Next right-rear scored peak | Reverse / strafe swings |
| --- | ---: | ---: | ---: |
| Inset control with clearance-before-touchdown | 0.043 mm | 0.393 mm | 39/40 / 51/52 |
| Fixed world XY ascent | 0.272 mm | 0.614 mm | 39/40 / 51/52 |
| Ascent with 40 ms body projection | 0.415 mm | 0.064 mm | 39/40 / 51/52 |
| Vertical-only ascent | 0.157 mm | 0.554 mm | 39/40 / 51/52 |
| Body projection plus missed-lift recovery | 0.415 mm | 0.064 mm | 39/40 / 51/52 |
| Missed-lift recovery alone | 0.043 mm | 0.917 mm | 39/40 / 51/52 |

Every run completed 12,000 steps with no held or
unsupported solver sample and penetration below 0.96 mm.
The projected ascent changed the FK-based clearance
decision without clearing the physical sphere, so its
recovery branch did not fire and it reproduced the
projection-only run. That is another reason to validate
the terrain-relative clearance evidence before using it
to settle flight ownership. The recovery-only variant
recognized the first missed lift but its temporary
state could still later emit touchdown for that same
attempt. The subsequent receiver patch made that
outcome terminal within the trial.

Between release and +135 ms the body fell 5.08 mm
in the control and 5.57 mm with projected ascent.
Average right-middle load was 4.65 and 4.57 N. The
ascent changed toe motion without recovering chassis
support during the exchange.


### Check whether front-right can take load sooner

The next screen redirected front-right toward the ground
while it was unloaded. It compared measured world XY,
issued world XY and a vertical-only correction. The final
joint slew and reach inset remained in use. The two
world-XY variants and the combined measured-XY plus
outgoing ascent stopped on invalid fusion height and
velocity between 39.100 and 39.125 s. No held or
unsupported solver sample preceded the stops.

The vertical-only variant completed, kept middle-left
below 1 mm at a scored 0.220 mm, and restored 52/52 strafe
swings. It repeated all 12,000 physics samples. The
reference retained 40/40 reverse and 49/49 strafe. The
first perturbation matched its control byte for byte at
39/40 reverse and 51/52 strafe. The largest penetration
among these completed runs was 1.59 mm.

Front-right did not load sooner. Its first normal impulse
above 0.00001 N s came at 38.945 s, 10 ms after the
control. The two world-XY cases took another 5 to 10 ms.
The vertical-only request changed the contact history
and the following swing without meeting the earlier
support objective.

### Separate ascent travel from the full stride

In the failed release capture, tibia travel alone needed
200 ms to reach the nominal apex at the 4 rad/s limit.
The femur needed 133 ms. Raising the toe 8 mm over its
measured XY instead gives an inset-feasible apex with a
65 ms joint-rate lower bound from the issued angles.
That shorter path spends less of the slot on horizontal
travel. The plant still needs time and support to realize
the ascent, and a suitable landing point for the next
stance.


The fitted ascent used the existing directional joint-rate
planner. It requested 12 mm of lift over the measured toe
and returned to a local landing within the 258 ms slot.
The planned apex was at 133 ms using the release pose and
125 ms when projecting body motion 40 ms ahead. The final
joint slew remained active. The local landing reduced
the requested stride of the affected swing.

| Longer route | Middle-left scored peak | Next right-rear scored peak | Reverse / strafe swings |
| --- | ---: | ---: | ---: |
| Local fitted ascent and landing | 0.113 mm | 7.288 mm | 39/40 / 52/52 |
| Local fit with body projection | 0.211 mm | 1.871 mm | 39/40 / 52/52 |
| Local fit plus vertical-only front-right descent | 0.068 mm | 5.913 mm | 39/40 / 52/52 |

All three fitted trials completed 12,000 physics steps,
with no held or unsupported samples and penetration
below 1.58 mm. The local fit recovered the next
right-rear swing on this route. Its middle-left sphere
never had a sample with both no manifold and zero
normal impulse, despite the experimental controller
emitting flight and touchdown events. In the first
135 ms after release, the chassis fell 4.58 mm and
middle-left still averaged 0.35 N of normal load.
Fitting the joint path inside the slot is insufficient
to ensure unload in the live plant.

Keep the fitted paths and receiver offsets as trial
evidence. Use the lift-ready forecast before release to
screen changes to continuing support, including chassis
attitude and reach along the issued support trajectory.
Score actual load transfer before committing the lift,
then keep a missed-lift outcome distinct from a valid
touchdown and check the next release. Controller event
labels and projected toe height require separate
validation against measured contact and clearance.

The temporary controller edits were restored. The
server rebuilt and nine focused tests passed. The
captures, trial patches, joint travel calculation and
complete-swing scores are in
/home/volly/pico/hexapod-evidence/wave-ascent-recovery-20261113.PRNSly.


## Check load transfer before middle-left release (2026-11-13)

The fitted-ascent control repeated all 12,000 physics
samples. At the 38.855 s release the chassis projection
was 0.86 mm inside the triangle of rear-left,
right-middle and front-left contacts. In a vertical-only
static balance about the chassis origin, right-middle
and front-left would carry 46.6% and 53.1% of the load.
Rear-left would carry about 0.4%. This estimate uses the
physical sphere positions and excludes middle-left.

The projection moved 3.39 mm outside the loaded hull
45 ms after release and 5.70 mm outside after 70 ms.
The limiting edge connected right-middle and front-left.
Front-right contact returned before the +95 ms sample,
where the projection was 85.96 mm inside the new hull.
The earlier exact-IK trial also crossed the edge while
middle-left cleared. Static geometry identifies the
brief support bottleneck and does not capture the
dynamic force and attitude response.

The first trial requested extra depth on rear-left,
front-left or both. Two variants held the measured
horizontal contact point while applying the same depth
request. The second trial compared retaining rear-right
world XY with 2 or 4 mm preload against a vertical-only
target. All passed through the 4 mm planning inset and
the existing final slew. The original motion request
and gait-change timing were identical across runs.

| Trial | Middle-left scored peak | First right-rear scored peak | Reverse / strafe swings |
| --- | ---: | ---: | ---: |
| Fitted-ascent control | 0.113 mm | 7.288 mm | 39/40 / 52/52 |
| Rear-left depth | 0.140 mm | 1.916 mm | 39/40 / 52/52 |
| Front-left depth | 0.117 mm | 10.888 mm | 39/40 / 52/52 |
| Both left supports | 0.054 mm | 0.117 mm | 39/40 / 51/52 |
| Front-left measured XY | 0.092 mm | 3.892 mm | 39/40 / 52/52 |
| Rear-left measured XY | 0.038 mm | 3.323 mm | 39/40 / 52/52 |
| Rear-right measured XY with 2 mm preload | 0.023 mm | 1.220 mm | 39/40 / 52/52 |
| Rear-right measured XY with 4 mm preload | -0.003 mm | 3.200 mm | 39/40 / 52/52 |
| Rear-right vertical-only | 0.083 mm | Incomplete | 39/40 / stopped |

The inset limited rear-left to roughly 0.01 mm extra
depth and front-left to 0.33 mm at release. The
measured-XY offsets shortened the emitted leg in some
of the relevant samples. With the rear-right anchor
the foot averaged 0.005 to 0.006 N from release to
+135 ms, versus 0.151 N on the control. It never became
the additional load-bearing support this trial sought.
The vertical-only rear-right run stopped at 39.365 s on
invalid fusion height and velocity. The other eight
runs completed 12,000 samples. No run had a held or
unsupported solver sample. Peak penetration was 2.04 mm.

The opt-in preview now excludes a future receiver from
the conditional hull if the command cannot reach its
landing by touchdown or the predicted stance leaves
the inset. An already planted support keeps its existing
membership treatment. The trace reports each candidate's
conditional membership. The test covers a target that is
reachable at release but is late for touchdown, and a
recovering foot with an infeasible intermediate pose.


### Wait for front-right while retaining the original command

A bounded, fixture-local hold waited on one or three
confirmed front-right samples and the existing exclusion
check. It left other legs' clocks running. The third
variant also reduced the body planner's translation to
65% during the wait. The input request and gait-change
time stayed the same.

| Hold variant | Wait | Middle-left scored peak | First right-rear scored peak | Reverse / strafe swings |
| --- | ---: | ---: | ---: | ---: |
| One confirmed front-right sample | 90 ms | 0.059 mm | 1.345 mm | 39/40 / 52/52 |
| Three confirmed samples | 100 ms | 0.127 mm | 0.905 mm | 39/40 / 51/52 |
| Three samples with eased body translation | 100 ms | -0.004 mm | 1.890 mm | 39/40 / 52/52 |

The wait used up the existing swing slot. Only the
translation-eased trial fit a local ascent at release.
It had 134 ms left and fit a 6 mm target. The foot
still carried load through its physical swing window.
All three trials completed 12,000 samples with zero
held or unsupported solver states.

The revised support preview changed 153 of 450 forecast
margins on the normal-controller route. Sixty-two went
from positive to negative when infeasible future supports
were excluded. The before and after controller builds
reproduced all 12,000 physics records, and all nine
focused tests passed after restoring the trial code.
Keep the correction in the preview. Leave the allocation
and hold policies in the experimental traces.

The next design needs to consider the support gap and
available swing time together before the existing release.
A hold needs a replacement slot and a compatible body
trajectory, with a bounded recovery if either is infeasible.
Check the following exchange against the same constraints
and count a skipped or missed lift in the route score.

Traces, geometry calculations, trial patches and scores
are in
/home/volly/pico/hexapod-evidence/wave-support-allocation-20261113.Jw4AeF.



## Reserve a replacement swing slot (2026-11-13)

The fixture held middle-left until front-right confirmed contact and the
existing exclusion check allowed release. It then reserved a fresh 240 to
242 ms slot. The original motion request, gait-change tick, reach inset
and joint slew limits stayed in force. The middle-half score uses the
gait phase. The elapsed middle half of the replacement slot is reported
separately where it differs.

| Longer-route trial | Middle-left scored peak | Middle-left peak in reserved slot | Next right-rear scored peak | Outcome |
| --- | ---: | ---: | ---: | --- |
| Fitted-ascent control | 0.113 mm | — | 7.288 mm | Complete |
| Replacement after one confirmed sample | 0.052 mm | 3.113 mm | 0.650 mm | Fusion stop at 39.320 s |
| Replacement after three confirmed samples | 0.321 mm | 3.781 mm | 0.264 mm | Fusion stop at 39.320 s |
| Replacement with following-leg hold | 0.052 mm | 3.113 mm | 0.650 mm | Fusion stop at 39.320 s |
| Replacement with brief translation easing | 0.124 mm | 4.400 mm | 1.628 mm | Fusion stop at 39.345 s |
| Replacement with translation eased through landing | 0.486 mm | 9.035 mm | 1.252 mm | Complete |
| Earlier 8 mm target with landing easing | 0.135 mm | 8.477 mm | 1.916 mm | Complete |
| Earlier 10 mm target with landing easing | 0.088 mm | 6.112 mm | 1.051 mm | Fusion stop at 39.370 s |
| Earlier 12 mm target with landing easing | 0.988 mm | 8.970 mm | 0.199 mm | Complete |

The three-sample dwell reached 0.506 mm in the elapsed middle half.
Easing through landing reduced the internal planar demand to 45% during
the hold and reserved slot and restored it over 160 ms. The first 1 mm
of physical clearance came 190 ms after release. The route kept 39/40
reverse and 52/52 strafe swings with 90.31% and 95.47% collection. The
maximum physical planar speed near the transition was 0.249885 m/s.
The truncated runs lost the qualified fusion height and velocity near
or above the 0.25 m/s planar envelope. Their results were available at
the query and they recorded no held or unsupported solver sample.
The earlier 12 mm target nearly reached the 1 mm gate on middle-left
and introduced a miss on right-rear. The earlier 8 mm trial completed
with the same clearance counts as the control and reproduced all 12,000
physics records when repeated with the wire capture.

On the reference route the eased fixture kept 40/40 reverse and 49/49
strafe swings. On the first perturbation it went from 39/40 to 38/40
reverse and kept 51/52 strafe. Neither alternate route logged a reserved
slot. The fixture could still change the fitted duration based on the
environment switch and affect a foot already in swing when the time
window opened. This comparison cannot qualify the slot policy. A
reusable version needs to arm at the actual release edge and pass an
explicit per-leg reservation to the executor.

### Match clearance to the physical contact geometry

The repeated wire capture allowed FK and the physical sphere to be
compared using the same joints, body pose and sample ID. Across all
six legs and 78 samples around the exchange, the sphere centre was
10.000 mm from the reconstructed FK point. The built-in physics
scene adds 10 mm to each hip anchor along the fixed mount direction.
The server's matching nominal mount coordinates omit this term. Adding
it in the diagnostic reconstruction reduced the maximum centre error
below 0.0001 mm.

On the 8 mm trial, at 39.000 s the uncorrected FK clearance was
1.211 mm while the physical sphere was only 0.213 mm clear. The trial
accepted touchdown at 39.065 s while the sphere was 0.107 mm into the
plane. The first no-contact sample above 1 mm was at 39.145 s with the
corrected calculation and the physics trace. The foot next carried
load after that flight at 39.300 s. The offset is horizontal in the
chassis frame and becomes a clearance error when the body tilts.
Use the correct geometry before interpreting the clearance latch or
changing its threshold.

A same-binary comparison changed only the trial's clearance latch.
The original 8 mm control reproduced all 12,000 physics records.
The corrected latch rejected the premature touchdown and never saw
1 mm of clearance. The fitted body-frame apex stayed in effect as the
body moved. The outgoing foot peaked at 0.213 mm over the whole slot,
the next right-rear foot peaked at 0.912 mm in its scored window,
and native fusion stopped at 39.390 s with an estimated planar speed
of 0.256 m/s.

A separate configuration test applied the offset to the entire WSL
geometry profile and used the standard server binary with the same
preview screens on both runs. The aligned profile stopped at 38.890 s
after clearing 25 of 44 completed reverse swings. Its matched control
completed the route with 40/41 reverse and 50/51 strafe. Peak floor
penetration grew from 0.880 to 2.059 mm. This rules out applying the
mount offset to all gait and estimator geometry as an isolated fix.

The zero-gravity alignment test now uses the bridge's body basis,
compares the sphere centre, and exits with failure on a mismatch.
Its previous return code reported success even when the diagnostics
reported errors. The rebuilt test measured 3.7 nm maximum foot-centre
error with the known simulator mount offset accounted for. All three
focused geometry tests passed.

### Carry the fitted lift through body motion

The next matched trials transported the fitted joint path's FK points
from the release pose into each current measured pose. They used the
simulator-specific hip offset when converting the point and checking
clearance. The world-vertical variant only applied the height
correction. The full world-path variant applied the horizontal
correction too. Both retained the existing reach inset and final
servo slew clamp.

| Corrected 8 mm trial | Middle-left scored peak | Middle-left peak in reserved slot | Next right-rear scored peak | Reverse / strafe swings |
| --- | ---: | ---: | ---: | ---: |
| Fixed chassis-frame target | 0.113 mm | 0.213 mm | 0.912 mm | 39/40 / stopped |
| World-vertical correction | 0.421 mm | 1.178 mm | 0.095 mm | 39/40 / 51/52 |
| Full world-path correction | 0.054 mm | 1.517 mm | 0.780 mm | 39/40 / 51/52 |

Both world-path trials completed 12,000 samples. Their first physical
clearance above 1 mm was 205 ms and 225 ms after release. The control
latch recognized clearance 10 ms later in each case. It confirmed a
subsequent touchdown at 39.300 s and 39.320 s respectively. The phase
slot had ended by then. The fixture could therefore hand the leg back
to ordinary stance before the contact sequence resolved. Peak planar
speed near the transition stayed below 0.20 m/s in both trials.

With the same world-vertical correction, the earlier 12 mm target
cleared 40/40 reverse swings. Middle-left reached 1.264 mm in the
middle half and 2.149 mm over the whole slot. It spent 70 ms above
1 mm and next carried load at 39.225 s. Strafe cleared 51/52, with
right-rear peaking at 0.487 mm in the scoring window and 0.783 mm
over the swing. The smooth 12 mm path cleared 39/40 and 51/52.
Both runs completed with zero held or unsupported samples. The
earlier path retained 90.31% reverse and 95.59% strafe collection,
with 1.095 mm peak penetration. The swing and geometry changes
remain experimental.

Right-rear switched from planned stance at 39.050 s, kept stance
kinematics until 39.095 s and returned to planned stance at 39.235 s.
The exclusion check first became positive at 39.200 s, leaving only
35 ms for a path that starts under that check. Ordinary swing
kinematics started 105 ms before the exclusion check went positive.
The 8 mm comparison had almost the same timing and cleared, so
a shorter budget alone does not explain the regression. The next
trial should jointly preview both releases against measured support,
including the right-rear trajectory during that 105 ms interval.
Give each leg a committed slot only when the predicted path and
support are feasible. Score both legs and the full transition before
keeping the allocation policy.

The captures, temporary patches and scores are in
/home/volly/pico/hexapod-evidence/wave-replacement-slot-20261113.8x8tBG.

## Coordinate the two releases (2026-11-13)

The wire repeat of the 12 mm world-vertical trial reproduced all
12,000 physics records. The following right-rear swing was then
compared with the 8 mm run that cleared it. At 39.175 s, right-rear
had gained 4.85 mm through joint motion and 3.12 mm from rising body
height, relative to 39.090 s. Chassis rotation took away 7.82 mm,
leaving 0.071 mm of clearance. At the same tick the comparison gained
5.38 mm at the joints and 3.42 mm in body height and lost 6.81 mm to
rotation, leaving 1.967 mm. This time-aligned split uses measured
joint angles and the corrected physical sphere centre.

The simulator's loaded hull and the controller's nominal exclusion
gate disagreed through the overlap. At 39.095 s the nominal result was
−14.94 mm. The chassis projection was 31.63 mm inside the observed
triangle with both swinging feet excluded. With the measured planar
velocity held for 50 ms that margin was 25.16 mm. The measured margin
fell to 20.67 mm at 39.175 s, with 13.63 mm on the same 50 ms forecast.
This is a static hull check with an observed-contact snapshot. It does
not prove future contact, reach or dynamic stability.

| Longer-route right-rear trial | Middle-left scored peak | Right-rear scored peak | Reverse / strafe |
| --- | ---: | ---: | --- |
| Matched 12 mm world-vertical control | 1.264 mm | 0.487 mm | 40/40 / 51/52 |
| Wait for nominal exclusion and reserve a new slot | 1.428 mm | 0.230 mm | 40/40 / 51/52 |
| Same wait, with easing during any new slot | 1.428 mm | 0.230 mm | 40/40 / 51/52 |
| Extend the swing tail by reserving 100 ms from phase 0.876 | 1.264 mm | 0.487 mm | 40/40 / 51/52 |
| Add measured tilt loss to the existing target at 2× | 1.264 mm | 0.488 mm | 40/40 / 51/52 |
| Lift 16 mm before horizontal transfer | 1.372 mm | 0.140 mm | 40/40 / 51/52 |
| Lift 16 mm with earlier horizontal transfer | 1.372 mm | 0.140 mm | 40/40 / 51/52 |
| Lift 23 mm before horizontal transfer | 1.348 mm | 0.039 mm | 40/40 / 51/52 |

Neither serial-wait trial obtained the nominal exclusion and its extra
slot never started. The contact-dependent hold also allowed intermittent
swing targets during the wait. The two serial trials had identical
physics. Extending the tail allowed the route to complete at 97.11%
strafe collection but mostly extended descent. Applying 1× and 3× tilt
correction stopped the route at 39.470 s and 39.475 s as estimated
planar speed crossed 0.25 m/s. All three tilt corrections spent much
of mid-swing on the same 4 rad/s joint bounds, despite changing the
Cartesian target by up to 8.6 mm in the 2× run. The lift-first trials
also missed and completed all 12,000 samples. No trial recorded a
held or unsupported solver sample.

### Allocate the available joint motion to lift

The fixed-command replay matched every captured state through the end
of the comparison. It first tested vertical attitude corrections on
the three loaded feet (rear-left, front-right and front-left). The
best right-rear result was 0.601 mm with half correction. The strongest
correction improved middle-left from 1.264 to 1.980 mm and reduced
right-rear to 0.071 mm. Applying the same attitude feedback to those
three stance feet did not recover both swings.

A second replay changed only right-rear's three joint commands. Each
5 ms step searched the current joint-rate box, with candidates from
the interval endpoints and the bounded nominal command. It required
the 4 mm reach inset and ranked candidates by world-vertical foot
position with a penalty for changing horizontal position. It also
required enough joint travel to return to the captured command by
39.360 s. Every other joint command matched its captured bytes.
The altered joint steps remained within 4 rad/s to float precision.

| Fixed-command replay | Middle-left scored peak | Right-rear scored peak | Right-rear peak in the swing | Right-rear time above 1 mm |
| --- | ---: | ---: | ---: | ---: |
| Captured command | 1.264 mm | 0.487 mm | 0.783 mm | 0 ms |
| Clearance priority for 70 ms | 1.260 mm | 2.196 mm | 3.625 mm | 85 ms |
| Clearance priority for 85 ms | 1.260 mm | 2.338 mm | 4.266 mm | 85 ms |

The 85 ms path deviated at most 7.80 mm horizontally from the bounded
nominal command during the search. Transition penetration stayed at
0.377 mm and peak planar speed was 0.210 m/s. The result shows that
the configured actuator limit still permits a joint path that clears
both feet on this command stream.

The matched live trials prioritized upward joint motion for 70 or
85 ms after right-rear began swing kinematics. Middle-left stayed at
1.260 mm and right-rear reached 1.771 and 1.782 mm in the scoring
window, with 85 ms above 1 mm in both runs. Right-rear next carried
load at 39.285 and 39.290 s. The first right-rear swing cleared, but
the full route stopped at 39.445 and 39.440 s when the fusion
estimate crossed the 0.25 m/s planar limit. Both stopped after
touchdown. The matched control completed all 12,000 samples. All
three runs recorded zero held or unsupported samples.

The 85 ms trial was slower than its control just after touchdown.
It then gained about 0.14 m/s from 39.350 to 39.425 s while the
controller was restoring planar demand. The corresponding control
gained about 0.03 m/s. The fixed-command replay with the clearance
change gained about 0.04 m/s over the same interval. A live lift
needs an explicit return through landing and the next support
exchange. The replay's future joint target at 39.360 s was available
from capture and cannot be assumed known in closed loop.

### Restore body demand through the second landing

| Live return to normal demand | Reverse / strafe | Strafe collection | Transition peak planar speed |
| --- | --- | ---: | ---: |
| 160 ms blend after confirmed right-rear stance | 40/40 / 52/52 | 95.01% | 0.224 m/s |
| 360 ms blend after the first slot expires | 40/40 / 52/52 | 96.62% | 0.229 m/s |
| 250 ms blend after confirmed right-rear stance | 40/40 / 52/52 | 94.18% | 0.230 m/s |

The three variants retained the directional 85 ms ascent. Both
scored feet reached 1.260 and 1.782 mm in every run. The contact
variants kept the eased internal body demand until right-rear was
in confirmed stance, with a timed ramp as a bounded exit if contact
was late. All three completed 12,000 samples and peak penetration
stayed at 0.951 mm with zero held or unsupported states. The 160 ms
contact-based run reproduced every physics sample on repeat. The
three walk-entry misses at 3.09 s remain in both control and trials.

The first reference and perturbation checks exposed an activation
defect. The reference activated the directional trial without a
replacement reservation. Its matched control also stopped during
the transition. The first perturbation finished but added a reverse
miss without logging a reservation. The follow-up fixture requires
a new stance-to-swing edge and passes the committed slot explicitly
to the executor. This lets the comparison distinguish a reserved
path from the ordinary fitted swing.

With the slot passed explicitly, the longer route reproduced the
12,000 contact-based trial records. The reference and first
perturbation both finished without arming a replacement slot or
directional ascent. The reference cleared 40/40 reverse and 52/52
strafe. Its ordinary fitted swing still ran, so it was not a
bit-for-bit comparison against the original reference control.
The perturbation reproduced its matched control's entire physics
trace, including its existing 39/40 reverse and 51/52 strafe scores.

Two nearby commands exercised the reservation on both runs. A
0.005 rad heading change and 0.005 rad/s yaw-rate change preserved
40/40 reverse and 52/52 strafe. Moving the transition 20 ms later
left right-rear clear at 1.793 mm but reduced middle-left to
0.532 mm, with 0.813 mm over the full slot. Both runs completed
12,000 samples without held or unsupported states. On the later
transition, right-rear started swing kinematics 5 ms later and
returned to physical contact 25 ms earlier than on the matched
longer route. The middle-left foot carried no appreciable load
during its scoring window. It stayed close to the plane, so a
different contact decision alone would not make it clear.

Keep the complete two-lift result as a reproducible diagnostic.
The next step is to plan the pair against the actual body path
across the transition. The first lift needs a clearance reserve
that survives modest changes in the next release and body height.
The second needs a rate-feasible return through landing. The trial
continues to use a fixture time window and specific legs. Its
results do not qualify a general activation policy.

### Fit the path with its executed velocity profile

The 14 and 16 mm apex requests both fell back to 12 mm when tested
with the smoothstep fitter. The trapezoidal velocity profile used
in the trial needs a lower peak rate for the same travel time.
Using that profile's own timing bound admitted the 16 mm apex,
with a 114.69 ms ascent and 236.71 ms command arrival in the same
241.71 ms slot. The world-vertical correction and final joint
slew clamp remained active.

| Same 16 mm profile | Middle-left scored peak | Right-rear scored peak | Reverse / strafe | Strafe collection |
| --- | ---: | ---: | --- | ---: |
| Longer route | 2.652 mm | 2.071 mm | 40/40 / 52/52 | 95.88% |
| Nearby heading and yaw | 2.237 mm | 2.581 mm | 40/40 / 52/52 | 95.31% |
| Gait transition 20 ms later | 1.003 mm | 3.313 mm | 40/40 / 52/52 | 94.81% |

The later transition reproduced all 12,000 physics records on repeat.
All three routes completed with zero held or unsupported samples
and peak penetration of 0.951 mm. The timing perturbation passed by
about 0.003 mm on middle-left. It still needs clearance reserve before
using the policy across a wider range of transitions.

The common swing fitter now supports an explicit trapezoidal velocity
profile and samples that same profile. Its regression checks a deadline
the default smoothstep cannot meet, directional rates, the apex hold
and arrival one control tick before the deadline. The controller still
selects its existing smoothstep by default. The production before
and after builds reproduced all 12,000 physics records on the longer
route. All nine rebuilt locomotion tests and three simulator geometry
tests passed. The two-release policy stays in the trial patches.

Trial patches, wire captures and route scores are in
/home/volly/pico/hexapod-evidence/wave-consecutive-releases-20261113.AFYFeE.
The production control path was restored after each trial.

## Check clearance across the gait-transition window (2026-11-13)

The shared trapezoidal fitter reproduced the earlier +20 ms run's
12,000 physics records when used by the trial executor. The 16 mm
apex in the 241.71 ms slot also passed at −20 ms. Delaying the
transition 40 or 60 ms brought back the middle-left miss, at
0.564 and 0.084 mm. Right-rear cleared in both runs and both routes
completed. Requests for an 18 or 20 mm apex fell back to 16 mm in
that slot. At 39.130 s the chassis was 2.3 mm lower in the +60 ms
run than on the nominal 16 mm run. The issued middle-left
body-frame height was 3.8 mm higher and the measured body-frame
height was 2.6 mm higher. More command height did not make up the
world clearance loss from the changed body path and contact timing.

At +60 ms, adding up to 25 or 40 ms of height retention within the
same slot raised the scored peak to 0.689 and 0.825 mm. The longer
hold reached 1.073 mm later in the swing. Projecting body rates
35 or 55 ms ahead and compensating the predicted loss reached
0.150 and 0.083 mm in the scored window. Moving the apex and
landing 6 or 10 mm inward used more ascent travel on this pose.
Both requests fell back to 12 mm and scored below 0.09 mm.
All these variants completed the route and left the clearance gate
unchanged.

### Score extra swing time against both clocks

An additional 30 ms admitted the 18 mm apex with a 126.09 ms
ascent. The nominal and +40 ms cases cleared both legs, then
stopped at the 0.25 m/s fusion envelope after the second landing.
Changing the return profile and slot length found the following
complete runs. The fixed window is 39.015–39.130 s for middle-left,
the middle half of the original slot on the 5 ms grid.

| Transition offset | Added slot | Demand return | Middle-left phase / fixed-window peak | Right-rear phase peak | Reverse / strafe |
| --- | ---: | --- | ---: | ---: | --- |
| 0 ms | 25 ms | 360 ms timed ramp | 4.793 / 3.361 mm | 2.056 mm | 40/40 / 52/52 |
| +40 ms | 25 ms | 360 ms timed ramp | 1.417 / 0.898 mm | 2.836 mm | 40/40 / 55/55 |
| +60 ms | 30 ms | 360 ms timed ramp | 1.189 / 0.941 mm | 8.585 mm | 40/40 / 52/52 |

Each run completed 12,000 steps with zero held or unsupported
samples. Peak penetration was 0.951 mm. The longer slot moves
the scoring window, and the two delayed runs still miss in the
original window. The +40 ms run with 30 ms extra reached 1.059 mm
in the original window but stopped at 39.465 s. Adding 40 ms
improved that peak to 1.282 mm and still stopped after landing.

At +40 ms with the 30 ms slot and the timed ramp, middle-left
contributed +0.401 N·s along simulator world X between 39.365
and 39.435 s, compared with +0.180 and +0.215 N·s in the
completed nominal and +60 ms timed-ramp runs. Over that interval,
the failing run's chassis X velocity went from −0.035 to +0.155
m/s. The impulse identifies a landing-to-stance comparison to
make with the same clearance path. The body-demand ramp alone
did not remove the excursion.

The +40 ms, +30 ms-slot run then isolated the outgoing foot's
touchdown anchor. Removing it, extending its fade from 75 to
150 ms, or fading it in over 25 ms gave identical clearance
through both swings. The fusion stops moved to 39.390, 39.520
and 39.440 s. The longer anchor reduced the early impulse and
the same foot still delivered +0.313 N\xc2\xb7s along world X from
39.435 to 39.500 s. This rules out an anchor fade change by
itself. The measured contact location, the stance stroke that
starts there, and the time the foot takes load need to agree
through the return to ordinary stance.

At +40 ms, holding the lifted height with the 25 ms extra slot
recovered the original scoring window. The 25 and 40 ms hold
variants reached 1.270 and 1.300 mm there, and 2.273 and
2.366 mm in the extended phase window. Both completed 12,000
samples, with 40/40 reverse and 52/52 or 55/55 strafe swings.
The shorter hold collected 96.23% of the strafe request.

At +60 ms, adding 35 ms to the slot passed the original window
by 0.026 mm and stopped at 39.450 s. Adding 40 ms to fit a
20 mm apex reached 0.927 mm in the original window and
stopped at 39.460 s. The 18 mm path with 30 ms extra and a
timed return remains the useful comparison for that offset.

### Use one timing bound for preview and fitting

The minimum-slot calculation uses the fitter's directional rates,
profile durations, apex deadline and arrival reserve. The opt-in
exchange preview reports the nominal smoothstep and trapezoidal
slot bounds, separately from raw joint travel. Both fields are
unavailable when the nominal waypoints or control tick are invalid.
They are kinematic predictions for the nominal path. Contact
membership and release still use the existing live checks.
The rebuilt production controller reproduced all 12,000 physics
records with the preview enabled.

### Check one slot across the transition offsets

The same trial profile used an 18 mm apex, 25 ms of extra slot,
up to 25 ms of lift-height retention, and a 360 ms timed body-demand
return. It cleared both feet at every sampled offset from −20 to
+60 ms. Middle-left reached above 1 mm within the original scoring window.
The +60 ms run reproduced all 12,000 physics records with the
same command and trial settings.

| Transition offset | Middle-left fixed / phase peak | Right-rear phase peak | Full route |
| --- | ---: | ---: | --- |
| −20 ms | 4.967 / 6.962 mm | 3.701 mm | Complete |
| 0 ms | 3.757 / 5.589 mm | 2.062 mm | Complete |
| +10 ms | 2.561 / 4.099 mm | 2.661 mm | Fusion stop after landing |
| +20 ms | 2.516 / 3.823 mm | 1.906 mm | Complete |
| +30 ms | 1.713 / 2.750 mm | 2.930 mm | Complete |
| +40 ms | 1.270 / 2.273 mm | 2.954 mm | Complete |
| +50 ms | 1.035 / 1.651 mm | 2.155 mm | Complete |
| +60 ms | 1.107 / 1.581 mm | 8.601 mm | Complete |

At +10 ms the estimated planar speed reached 0.250061 m/s at
39.495 s, after right-rear had carried load again at 39.290 s.
All eight runs had zero held or unsupported samples. Maximum
penetration was 2.073 mm. Adding 30 ms instead of 25 ms at +40 ms
improved the local score and again stopped after landing. The
+50 and +60 ms results leave only 0.035 and 0.107 mm of clearance
reserve in the original window.

### Check touchdown-based demand return

Starting the return from confirmed right-rear stance, with a bounded
time-based exit, completed the +10 ms route at both 160 and 250 ms
ramp durations. The 160 ms run collected 96.18% of strafe and the
250 ms run collected 94.98%. Both cleared 40/40 reverse and 52/52
strafe swings. Nominal runs with those two returns stopped at
39.490 and 39.505 s with estimated planar speed 0.256218 and
0.251773 m/s. The original nominal run with the timed return
completed. An earlier nominal attempt under parallel load hit the
lockstep phase check at 31.230 s, before either release changed.
The isolated repeat reached the post-landing speed stop.

In the two speed-stop cases, middle-left contributed +0.421 and
+0.423 N·s along simulator world X over 39.350–39.450 s.
The corresponding passing runs contributed +0.288 and +0.295 N·s.
The pre-IK planar target-to-measured gap peaked at 112–118 mm in
those failures and 98–103 mm in the matched passes. The trace gap
describes the Cartesian target before the final joint slew limiter.
The measured impulse and gap point to the outgoing foot's loaded
stance recovery as the next change to isolate.

### Replay the landed leg commands in isolation

The +10 ms timed-return replay reproduced the recorded physics
state through the last accepted step at 39.490 s. A second replay
blended in the passing contact-return joint commands for middle-left
from 39.300 s over 50 ms. It kept the other five legs' commands byte
for byte and limited the modified joint steps to 4 rad/s. The
right-rear substitution used the same procedure and timing.

| Substitution | Peak physical planar speed | Middle-left world X impulse |
| --- | ---: | ---: |
| Captured commands | 0.24939 m/s | +0.421 N·s |
| Middle-left only | 0.22740 m/s | +0.350 N·s |
| Middle-left coxa only | 0.24788 m/s | +0.361 N·s |
| Middle-left femur and tibia only | 0.24653 m/s | +0.386 N·s |
| Right-rear only | 0.25211 m/s | +0.422 N·s |

Impulse is integrated over 39.350–39.450 s. Every replay had
zero held or unsupported samples and less than 0.29 mm
penetration in the comparison window. Coordinating the three
middle-left joints removed 22 mm/s from the peak. Coxa alone
removed 1.5 mm/s, and the femur–tibia pair removed 2.9 mm/s.
The response depends on the whole landed leg. The donor commands
come from a completed capture. This establishes a useful lever
for stance recovery in live control and does not qualify a
replay-based motion policy.

The experiments, reproducible trial launcher and trace scores are in
/home/volly/pico/hexapod-evidence/wave-clearance-reserve-20261113.hQxyfc.

## Seed the first stance stroke at measured touchdown (2026-11-13)

An isolated rebuild of the earlier trial reproduced all 7,900 physics
records of the +10 ms speed stop. The new comparison kept its lift,
body-demand ramp and support checks. At confirmed middle-left
touchdown the stance planner projected the measured world XY into the
current stance-height slice. It shifted both the stance integrator
and its stroke origin by the same amount, then solved IK for the
whole leg. The existing joint slew limiter remained active. This
replaced the brief runtime blend to the old stance trajectory. The
requested stance correction at handoff was 103 mm on the nominal
route and 113 mm at +10 ms. Those figures describe the planner's
reference shift before rate limiting.

The 40 ms anchor and the single-update stance rebase each completed
all eight offsets from −20 to +60 ms and the combined 0.005 rad
heading / 0.005 rad/s yaw perturbation. Each completed 12,000 samples
with 40/40 reverse and 52/52 strafe swings clear. Strafe collection
was 95.91–99.12% with the 40 ms anchor and 95.91–99.30% with the
single-update rebase. The largest penetration across the accepted
runs was 1.735 mm, with zero held or unsupported states. Several
parallel attempts stopped on simulator dispatch before the changed
transition. The affected one-update cases completed when repeated
in pairs.

| Return to stance | Nominal route | +10 ms route | +10 ms middle-left X impulse |
| --- | --- | --- | ---: |
| Previous runtime blend and 360 ms demand ramp | Complete | Fusion stop | +0.421 N·s |
| One update seeds the stance and stroke origin | Complete | Complete | +0.150 N·s |
| Hold measured XY for up to 40 ms, then integrate stance | Complete | Complete | +0.161 N·s |
| Common joint-step fraction with the previous anchor | Complete | Fusion stop | +0.420 N·s |
| Common joint-step fraction with a 125 ms anchor fade | Complete | Complete | +0.294 N·s |

Impulse is integrated over 39.350–39.450 s. The one-update rebase
reduced the +10 ms physical speed peak from 0.249 m/s through the
last accepted control step to 0.107 m/s across 39.300–39.600 s.
A common fraction for the three joints alone retained the old
reference and the failure. The one-update result separates changing
the stance origin from holding it during the first part of stance.

The 40 ms variant also completed the +40, +50 and +60 ms routes
with a 30 ms slot extension, including the +40 ms configuration
that previously stopped after touchdown. Their original-window
middle-left peaks were 1.316, 1.080 and 1.154 mm. An 18.5 mm apex
raised the +50 ms peak to 1.353 mm and lowered the +60 ms peak to
1.030 mm. Both routes completed. The measured touchdown handoff
solves the named post-landing speed stop on these routes. Clearance
reserve near the latest transitions is still small.

The trial binaries, source, launchers and score records are in
/home/volly/pico/hexapod-evidence/wave-coordinated-stance-20261113.p1sWTG.
The scored trial still uses the fixture's carried swing and designated
outgoing foot. The production controller was built separately.

### Detect the returning foot from contact and gait history

A test-local per-leg history retained the flight across WAVE exit. It
required an unloaded sample with geometric clearance, two consecutive
confirmed contact samples, and stance authorization before rebasing
the stroke. The returning leg and time came from those observations.
The earlier swing-slot and body-demand trials were still enabled.

All nine routes completed with 40/40 reverse and 52/52 strafe
swings clear, 97.62–99.82% strafe collection, zero held or unsupported
samples, and 0.951 mm maximum plane penetration. The +10 ms route
reproduced all 12,000 physics records with the UDP capture in place.
Across 17 middle-left command samples around touchdown, peak wire
rate was 4.000008 rad/s, within float precision of the 4 rad/s limit.

With the earlier fixture-specific swing trials removed, both runs
of the handoff A/B completed. Clearance was still 40/41 in reverse
and 50/51 in strafe. The missed reverse middle-left swing at 36.035 s
was still bearing light load as its target rose. Rear-left in strafe
reached 0.219 mm in the scored middle half and about 1 mm later.
Both had positive liftoff authorization. The standalone handoff
first changed the physics at 39.155 s, after the first miss. These
are clearance misses before touchdown. The standalone handoff
changed strafe collection from 98.84% to 98.15%.

### Isolate the two clearance misses on the standalone route

The simulator showed light load through much of both missed swings.
At 36.175 s middle-left's pre-slew target was about −91 mm
body Z and measured FK was −120 mm. The foot remained on the
plane. At 39.275 s rear-left's corresponding values were about
−37 and −123 mm. Rear-left reached about 1 mm only late in
flight. Both legs were authorized to lift. The existing fitter
reported 263 ms available for middle-left, 247 ms of nominal
rate-box travel before profile timing, and a 548 ms lower bound
for its shortest replacement candidate. The replacement bound
describes joint kinematics. Tracking prediction runs only on
a fitted candidate. The controller did not execute a fitted path.

A test-local sweep selected the best step in the existing three-joint
rate box for world-vertical clearance with a cost on horizontal
displacement. An override through 30% of swing recovered neither
original miss in its fixed window. Increasing the horizontal cost
selected the original commands. Extending the override through 40%
of swing lifted both original feet, but produced five different
reverse misses and a 0.254 m/s fusion stop at 39.490 s. Between
39.340 and 39.485 s, the changed route carried zero impulse on
rear-left and developed +0.359 and +0.240 N·s along simulator
world X on middle-left and front-right.

Extending the touchdown history to include receivers that swing
after the gait switch preserved the original two misses by itself.
Together with the longer middle-left lift trial it completed and
cleared 51/51 strafe swings, with reverse clearance at 36/41.
Its change to the first lift shifted contact timing well beyond
the overridden leg. Keep these comparisons in the trial. They
establish the need for a feasible receiving stance and an ending
joint target when previewing the swing, alongside its lift.

A rear-left-only lift with the receiving-contact handoff completed
with 40/41 reverse and 51/51 strafe swings and 98.46% strafe
collection. A middle-left-only lift through 40% of swing reproduced
the downstream misses and stopped at 39.490 s. Starting that lift
later, at 20% of swing, completed and recovered the original
middle-left swing. Four subsequent reverse swings missed, leaving
37/41 reverse and 51/51 strafe. All of these runs had zero held or
unsupported samples. Address the middle-left transfer before
considering the standalone rear-left change for rollout.

### Compare available time with the complete swing profile

The live release audit now reports full nominal timing bounds for
each profile alongside raw joint travel. At the captured
middle-left release, the 247.177 ms travel bound fits in the
263.121 ms slot. The same waypoints need at least 375.766 ms
with smoothstep or 306.436 ms with trapezoidal velocity. The
43.315 ms trapezoidal shortfall is a kinematic lower bound.
Directly fitting smaller apex heights with landings anywhere from
the issued foot's own XY to the nominal landing still needed at
least 431.989 ms for the sampled 8–18 mm clearance candidates.
Their approach geometry demands more travel from the issued
stance pose.

Using the full smoothstep budget to trigger replacement reproduced
all 12,000 records of the rear-left-only run. No replacement in
the existing family fit the captured middle-left swing. Selecting
trapezoidal fits throughout the route admitted other swings and
completed at 38/42 reverse and 50/50 strafe, so it was not retained.
The production change is limited to reporting the two bounds.
The rebuilt production route reproduced all 12,000 physics records.

## Prepare middle-left before the reverse release (2026-11-14)

The stance-exit preview now reports the trapezoidal slot bound as well
as directional travel. On the standalone route, the preview predicted
322.922 ms for the nominal path and 240.164 ms available. It ran 85 ms
before release and predicted the issued toe within 0.593 mm. At release,
the corresponding values were 306.436 and 263.121 ms. The same nominal
path needed 414.241 ms if timed from the measured joint position.
The extra 107.805 ms estimates joint travel from the measured
position under the configured rate limits.

A frozen geometry search used the configured 4 rad/s joint limits and
4 mm annulus inset. With 100 ms for stance preparation, 8 mm of planar
displacement at the issued toe height shortened the bound to 286.991 ms.
Allowing a 3 mm vertical change at the same planar cap shortened it to
262.642 ms. The most useful direction depended on which joint limited
the ascent. These are reachable command configurations. The search
did not certify that the foot would stay loaded or that the body would
follow the frozen pose.

The live trial kept the ordinary support gate for release. Three
planar-only preparations still missed the issued timing bound. Six
preparations that eased stance preload admitted an issued trapezoidal
fit. Their recorded bounds from the measured joints still exceeded the
available slot. All nine trial routes completed, with zero held or
unsupported samples and maximum penetration of 2.040 mm. The best
middle-left clearance in its scored window was only 0.040 mm.
In the 8 mm planar / up to 6 mm preload-relief run, the chassis was
1.6 mm lower on average in the 36.100–36.210 s window than in the
control. Middle-left carried about 1.31 N there versus 0.21 N. The
issued fit did not establish physical liftoff under the changing load.

A separate trial combined the prior directional lift with a 3 mm depth
request on the two already-contacting supports, right-middle and
front-left. The original middle-left swing reached 1.651 mm in
36.100–36.210 s. Its mean load fell to 0.02 N, and the chassis
averaged 158.33 mm versus 151.04 mm in the control. Front-right's
load arrival shifted from 36.160 to 36.400 s, and the full route
fell from 40/41 to 37/45 reverse swings clear. It still completed all
53 strafe swings. Applying a reverse touchdown rebase after the
earlier directional-lift trial also left subsequent misses. The
40 ms version completed at 36/40 reverse and 48/49 strafe.

### Carry the receiving foot into support

In the local clearance pass, front-right was already scheduled for
stance while it was still off the plane. A descent correction limited
to planned swing therefore reproduced all 12,000 physics records.
Allowing that same rate- and reach-bounded correction during contact
search restored load at 36.360 s, 40 ms earlier, and preserved
middle-left's 1.620 mm clearance in the original fixed window.
The selected trial completed with 40/41 reverse and 51/51 strafe
swings, 83.45% reverse and 100.33% strafe collection, peak penetration
of 0.880 mm, and no held or unsupported states. Starting the search
correction 25 ms earlier led to a fusion speed stop. Allowing a larger
descent correction completed at 39/41 reverse. These are fixture
screens with distinct downstream contact histories.

The remaining miss in the selected trial was right-rear at 37.590 s.
Its first authorized lift tick at 37.590 s was interrupted by a
support hold. The sustained release came at 37.630 s. Physical clearance reached just
0.068 mm. After release, the nominal swing had 194 ms remaining,
while the minimum raw joint travel through the nominal lift and
landing was 366 ms. This is a delay that consumes a finite swing
slot. Waiting for support by itself does not reserve time to fly.

### Start the right-rear lift after the support hold

The trial searched the existing directional joint-rate box for upward
toe travel, with the 4 mm reach inset and up to 12 mm of planar
deviation from the issued target. The normal support gate still
authorized lift. Starting the 75 ms lift priority at the first
authorized tick cleared 41/41 reverse and 51/51 strafe swings by
phase. Right-rear reached 0.970 mm in its original 37.645–37.745 s
window. The hold had interrupted the start of the priority period.

Starting the same priority at the sustained release raised the
fixed-window peak to 2.165 mm with a 55 ms priority and 3.812 mm
with 75 ms. Both completed 41/41 reverse and 51/51 strafe swings.
Replacing the phase proxy with a measured contact during a planned
swing hold, followed by the ordinary authorization, matched all
12,000 physics records of the nominal 75 ms trial. The wire capture
from the first-tick trial showed 4.000 rad/s peak target rates on
the three affected feet and consecutive position changes consistent
with that limit to float precision.

The 75 ms screen passed the phase-based swing score on six transition
times between 38.980 and 39.060 s, including the nominal 39.000 s.
Each run had 41/41 reverse and 51/51 strafe swings clear, 83.19%
reverse and 96.95–100.39% strafe collection, peak penetration of
0.880 mm, and zero held or unsupported samples. Middle-left reached
1.620 mm in its original window on all six and right-rear reached
3.812 mm. Rear-left reached 0.695 mm in its original 39.225–39.330 s
window at the +20 ms transition. It lifted in that window and
exceeded 1 mm by 39.345 s, within the existing scored swing phase.
The trace shows both a later swing start and slower clearance
growth. This is a remaining elapsed-time margin issue.

### Build elapsed-time margin at the strafe handoff

The identical-binary comparison kept the right-rear support-event
trigger and varied the rear-left lift request after its normal release.
At the +20 ms transition, the new binary's control reached 1.978 mm
in the original rear-left window. Prior replays with different
binaries reached 0.695 mm and diverged at 39.180 s, before the
rear-left change first affected physics at 39.265 s. Use the
identical-binary comparison for the lift effect. The 75 and 90 ms
screens reached 4.062 and 4.817 mm at +20 ms, respectively.
The shorter screen also passed the nominal run.

With the 75 ms setting, all six transition timings scored 41/41
reverse and 51/51 strafe swings clear. All three fixed windows
also cleared the same 1 mm floor on every run. Middle-left reached
1.620 mm and right-rear 3.812 mm in every run. Rear-left ranged from
2.772 to 7.760 mm. Reverse collected 83.19% of commanded travel and
strafe 97.51–98.47%. All runs finished at 12,000 samples with zero
held or unsupported states and at most 1.728 mm penetration.
The +20 ms trial repeated with an identical 12,000-record trace.
Keep the shorter lift request as the fixture reference.

The three pre-existing walk-entry misses in the first forward segment
persisted. The first tripod began its planned swing at 3.090 s with
all three contacts still carrying load. Its planned lift reached
about 12 mm at 3.100 and 3.120 s, while all three physical contact
spheres were still on the plane. At 3.140 s the phase had reached
0.843 and nominal lift was only 1.55 mm. This gives a separate
entry case for the same rate and measured-clearance checks.

A read-only check against the production preview at 35.925,
35.965 and 36.005 s identifies right-middle and front-left as the
continuing contacts with positive reach reserve for middle-left's
release. The next release forecast identifies front-right as a
future receiver with no observed contact. At 36.085 s the trial
still predicted a 17.4 mm gap and 791 ms to touchdown at the
instantaneous descent rate, with 148 ms to the next release.
That gap and arrival deficit can cue a contact-search adjustment.
The forecast is conditional. Keep observed contact and the live
support gate authoritative.

The preview-only production replay matched all 12,000 physics records.
Nine rebuilt locomotion tests passed. Trial builds, captures and scores
are in /home/volly/pico/hexapod-evidence/wave-stance-exit-20261114.jCuCYF.

## Give the first tripod time to lift (2026-11-14)

The forward-entry trace showed a compressed lift during the all-stance
to TRIPOD blend. The first tripod became eligible to swing 90 ms after
WALK. Its middle 25–75% phase occupied 25 ms, and none of the three toes
reached 1 mm. During this part of entry, the stride accumulates while
the duty factor falls from 0.94 toward 0.50 and the second tripod's
offset grows toward half a cycle. The first lift depends on all three
rates. Its planned vertical motion can finish before the plant unloads.

Changing only the initial phase-offset blend moved the first release
15 or 45 ms earlier and still left all three feet below the 1 mm score.
A separate upward-priority test kept the existing schedule and the
4 rad/s joint rate box. It also failed all three entry swings. The best
scored toe clearance across those local lift trials was 0.024 mm.

A full first swing with settled timing gave 11–17 mm of clearance.
Its second tripod began 875–950 ms after WALK in the 90 and 150 ms
all-stance variants, outside the existing 360 ms planned-coverage
contract. Those variants are unsuitable for short movement bursts.

The shorter trial started the entry in six-foot stance and gave the
first swing a 300 ms timing slot before returning to adaptive cadence.
The second tripod was scheduled within 315 ms on the tested routes.
All three first swings crossed 1 mm in slow forward, nominal forward,
faster forward, reverse and strafe. The minimum per-leg peak across
these runs was 7.998 mm. The nominal forward score improved from
39/42 to 42/42, and forward collection rose from 95.63% to 97.58%.
The other four matched entry runs completed 1,100 samples each with
zero held or unsupported states. Two successive 360 ms start/stop
bursts still scheduled both tripods, with 7.1 mm and 4.3 mm of
estimated forward travel versus 6.0 mm and 5.1 mm in the control.

On the full route, the 300 ms setting finished all 12,000 samples
with zero held or unsupported states and 0.753 mm maximum
penetration. It cleared 32/38 reverse swings and all 52 strafe
swings. Six reverse misses moved to different releases than those
addressed by the earlier fixture. The 400 and 500 ms settings also
left reverse misses. The initial 300 ms result justifies further
testing of a finite first swing, with broader reverse coverage
required before adopting it.

### Select support roles from the exchange preview

The existing opt-in exchange trace now lists continuing support
candidates with positive reach reserve and airborne receivers that
need observation. A candidate receiver must have a positive observed
gap, no observed contact, and either a later arrival estimate than
the release or an unknown arrival time. It has no support authority.

At 35.965 and 36.005 s, the production trace selected right-middle
and front-left for middle-left's release. The following preview
marked front-right as an unconfirmed receiver for right-rear's
release. On the previous successful fixture, the identical-binary
simulation compared those live picks with the hard-coded identities.
Both scored 41/41 reverse and 51/51 strafe and produced the same
12,000 physics records. The trial retained its original trigger and
timing windows. With the 300 ms entry enabled, that time window did
not encounter the intended release and the same role override
produced no changes.

The later reverse misses required two different responses. Three of
six were held for 75–105 ms in the scheduled swing and reached peak
mid-swing loads of 3.8–7.4 N. The other three had immediate release
authorization, but their peak clearance across the entire swing
was only 0.057–0.914 mm. Earlier clearance cannot be inferred from
authorization alone. The next policy must observe contact and
remaining lift and landing time on each actual release.

### Adapt the WAVE lift to observed clearance

The route with the longer opening swing exposed different reverse
releases. The prior support preparation did not run at those times.
A simulator-only trial removed the fixed leg and route-time checks
from the WAVE lift-priority decision. It retained the ordinary release
gate and applied the same 4 rad/s step bound, 4 mm reach inset and
12 mm planar bound. The observed ground gap uses the simulator's
contact-sphere geometry, including the 10 mm mount correction.
It tested priority after a support hold and when an authorized swing
was still below 1 mm at 20% phase.

At 75 ms, the hold-only version scored 30/39 reverse swings. Checking
early clearance as well raised it to 37/39, versus 32/38 with the
trial disabled. Both remaining misses crossed 1 mm late in their swing.
In the first, middle-right was carrying about 5 N and received normal
lift authorization only after 75% phase. In the second, rear-left
reached 1.055 mm at phase 0.754 as TRIPOD was taking over.

The identical-binary duration comparison scored 38/38 reverse
swings at 55 ms and 37/39 at 75 ms. At 90 ms, the scenario stopped
at 39.195 s when fusion could not use the completed state. The 55 ms
reference scored 42/42 forward, 38/38 reverse and 52/52 strafe on
the nominal route and reproduced all 12,000 records in a repeat.
Across four WAVE-to-TRIPOD timings, all reverse swings cleared.
Strafe scored 52/52 at nominal and +20 ms, and 51/52 at −20 and
+60 ms. The two misses were rear-left in the first strafe swing,
at 0.035 and 0.404 mm. All four runs completed with no held or
unsupported samples, at most 2.006 mm penetration, 84.04–84.05%
reverse collection, and 96.51–102.05% strafe collection.

Keeping the lift policy active through the first 250 ms of the
TRIPOD handoff still cleared all 38 reverse swings on each run.
It retained 52/52 strafe at nominal and +20 ms and 51/52 at the
other two timings. Early priority improved the remaining peaks to
0.140 and 0.666 mm. At −20 ms that foot was still carrying about
5 N at phase 0.355 and was first seen authorized after the midpoint.
At +60 ms it had authorization and remained close to the plane.
All four runs completed with zero held or unsupported states and
at most 1.961 mm penetration. The old middle-left and right-rear
fixed windows now precede the corresponding swings and remain
below 1 mm. Retain the 55 ms WAVE result as a phase-scored
reference, and keep the earlier fixed-window fixture separately.

The route still had one RIPPLE miss at the previous TRIPOD-to-RIPPLE
handoff. It crossed 1 mm just past the scored phase at 21.235 s.
Applying the same priority across all RIPPLE swings cleared that miss
but left 36/39 reverse and 52/54 strafe, so keep the narrower WAVE
reference for now.

The rebuilt production replay reproduced all 12,000 physics records.
Five focused CTests passed, including the support-selection
regressions. The live walk-entry tracking CTest also passed.
Captures and trial builds are in
/home/volly/pico/hexapod-evidence/tripod-entry-20261114.6PxAxz.

## Finite opening swing and gait handoffs (2026-11-14)

The new foothold trace measures normalized swing-phase change between
consecutive scheduled swing samples. At 3.095 s on the baseline
route it measured 27.64 swing fractions per second, versus 2.17
from the nominal slot. This explains how a 25 ms middle-swing
window can occur without a similarly short nominal duration.

Replacing an interrupted swing with a 110 ms per-leg slot raised
the −20 ms strafe handoff clearance from 0.140 to 0.457 mm and
lowered the +60 ms result from 0.666 to 0.487 mm. The 160 ms
requests were rejected by the continuing-support projection.
The 1 mm gate was unchanged. Give phase changes enough time for
support recovery before trying to reserve longer flight.

A 525 ms blend into TRIPOD cleared all strafe swings at the four
initial transition times with the 300 ms entry and 55 ms WAVE lift
priority. Applying 525 ms to TRIPOD-to-RIPPLE as well cleared the
early front-right miss. That also shifted WAVE support history.
The nominal 525 ms RIPPLE blend stopped on the fusion gate. A
20 ms start delay and 60 ms WAVE lift cleared the nominal route,
but two of six timings each had a strafe miss. Tuning just the
RIPPLE lift restored that foot only with longer interventions that
also exceeded the native fusion velocity envelope downstream.

The most repeatable trial used a 10 ms delay before the 525 ms
RIPPLE blend, 430 ms into WAVE, and 525 ms into TRIPOD, with the
55 ms observed lift priority. With all fixed route-time and
leg-specific overrides off, it cleared every completed swing in
all six complete routes. All runs had zero held or unsupported
samples and penetration below 1.43 mm. The result motivates
the integrated opt-in, whose runtime can be screened on other
routes without the fixture's custom binary.

The first integrated opt-in run placed lift priority before the
link governor, near-cap snap, and final actuator clamp. It
cleared all RIPPLE and reverse swings across six transition
times. It left one strafe miss at +50 ms, where rear-left briefly
had clearance to release at its first scheduled tick, then
reloaded to about 7 N. The gate reopened at phase 0.48 after
most of the initial lift time had elapsed. Restarting ascent
priority after that measured hold raised the peak to 0.324 mm.
Using 75 ms just during the WAVE-to-TRIPOD handoff raised it
to 0.975 mm with the existing descent cutoff, leaving the
unchanged clearance gate narrowly unmet.

The integrated opening still scheduled both tripods at 10 and
315 ms in each of two successive 360 ms start/stop bursts.
It cleared the first tripod in slow forward, faster forward,
reverse and strafe runs. The added scheduler CTest checks the
five-millisecond start, repeat entry, and preview/update
equivalence. With the option unset, the integrated full route
reproduced all 12,000 baseline physics records.

### Integrated handoff scorecard

The main server build uses 507.5 ms into TRIPOD from WAVE with the
configured 350 ms baseline. The rearmed lift priority can run for up
to 75 ms and stops by 75% of the scheduled swing. The ordinary release
gate, reach checks, and actuator limits still apply. The route uses
native lockstep physics with the flat built-in scene.

The table counts one completed swing per foot, using the highest
physical sphere clearance in the middle 25–75% of scheduled swing.
Travel is integrated body velocity projected along the requested
heading. The nominal and shifted events are explicit scenario inputs.

| WAVE to TRIPOD offset | Swings above 1 mm | Lowest peak (mm) | Worst penetration (mm) |
| --- | ---: | ---: | ---: |
| −20 ms | 273/273 | 2.911 | 2.037 |
| −10 ms | 273/273 | 2.911 | 1.050 |
| 0 ms | 273/273 | 2.911 | 2.051 |
| +10 ms | 273/273 | 2.911 | 1.050 |
| +20 ms | 273/273 | 2.911 | 1.253 |
| +50 ms | 273/273 | 2.508 | 1.050 |
| +60 ms | 273/273 | 2.911 | 1.050 |
| +75 ms | 273/273 | 2.911 | 1.050 |

All eight completed 12,000 physics steps with zero held or unsupported
states, at least 86.13% along-command collection per segment, and no
simulator preview workload. The unselected build matched all 12,000
baseline physics records. Six focused CTests passed. The earlier
middle-left and right-rear fixed windows still miss because the
schedule places those swings elsewhere. Keep the earlier fixture
for those elapsed-time assertions.

Two additional route changes distinguish the next problems. Moving
TRIPOD-to-RIPPLE from 21.000 to 21.040 s leaves one later front-left
reverse miss at 37.405 s. The continuing margin is +57 mm about
73 ms before the release, then −47 mm about 34 ms before it. Front-right
has gone from continuing support to a receiver. Front-left remains
loaded for 120 ms in the scored swing, and first becomes authorized
near 84% phase. Moving RIPPLE-to-WAVE 40 ms later leaves one
middle-left reverse miss at 36.770 s despite authorization from
the first tick. It peaks at 0.815 mm in the scoring window and
1.53 mm later. Both full routes had zero held or unsupported states.
Moving RIPPLE-to-WAVE 40 ms earlier stops at 39.240 s on an unusable
native fusion sample near 0.255 m/s. Dispatch reaches 1.45 ms
and the stop has zero held or unsupported physics states.

The nominal middle-right reverse swing at 30.240 s starts with the
foot already 2.91 mm clear and negative liftoff margin. It touches
again 45 ms later. At 30.295 s the contact response sends normalized
phase 0.954 from scheduled phase 0.204. Stance kinematics briefly
hold and the remaining swing restarts at 31% of its scheduled slot.
The 1 mm clearance is recovered by 30.400 s, after 70 ms of contact
within the middle half of the swing. This is a contact sequencing
issue even though the peak-clearance gate passes.

Starting authorized WAVE lift priority at 13% phase instead of 20%
cleared all 275 scored swings on the +40 ms RIPPLE-to-WAVE route.
The +40 ms TRIPOD-to-RIPPLE route still missed one reverse swing
and the nominal route stopped on the fusion validity gate near
0.255 m/s after ten reverse clearance misses. The opt-in keeps
the 20% trigger. The existing early-contact phase screen was also
tested on the nominal route. That run stopped on a dispatch delay
at 33.590 s, so it does not establish a route benefit.

The exchange preview now reports each foot's
`continuing_through_swing` flag and the sampled hull margin
`continuing_swing_margin_m`. A persistent foot must already be
planted, remain in scheduled stance, and stay within the reach
inset through the outgoing swing's nominal end. The hull margin
is unavailable with fewer than three such contacts. This is a
constant-twist forecast using the current schedule. It leaves the
existing contact membership and live liftoff checks in charge.
The 37.325 s preview predicts 57 mm of support margin at the
front-left release. Front-right is the sole foot forecast to persist
for the full swing. The 37.365 s preview classifies front-right as a
receiver and predicts a negative margin at release. With the new
diagnostics active, the nominal and late TRIPOD-to-RIPPLE replays
each reproduce their corresponding 12,000 prior physics records.

Evidence, including the actual scenario-time shifts and matching-binary
comparisons, is in
/home/volly/pico/hexapod-evidence/gait-handoff-20261114.SMyect.

### Forecast support through a scheduled exchange

The +40 ms TRIPOD-to-RIPPLE route showed why the receiving target
can be too late. In planned stance, front-right lost contact near
37.34 s. The vertical recovery was already using its 14 mm limit
and the issued target still rose from 5 to more than 11 mm above
the remembered ground point. The next front-left release became
unsafe as that support disappeared.

The forecast now checks changing support membership across the
outgoing swing. It uses observed planted points while they remain
reachable and modeled later arrivals once both issued and measured
joint travel can reach the landing target. One control sample is
reserved after that travel estimate. The scan evaluates both sides
of each scheduled departure or arrival, as well as poses in
between. `first_swing_support_shortfall_s` is relative to the
forecast tick. `conditional_swing_margin_m` is available when
three or more contacts are forecast at every sampled instant.
Both are planning observations and the ordinary live gate still
authorizes each lift.

On the 37.325 s preview, the 57 mm margin at release hid a
forecast shortfall about 24 ms into the outgoing swing. The
revised forecast has tests for sustained support, a departing
foot whose replacement arrives late, and paths that exceed the
reach inset. Joint travel gives an earliest possible arrival.
Actual contact and load transfer can take longer. All six focused
CTests passed. With the horizon diagnostics active, the shifted
route reproduced all 12,000 original physics records byte for byte.
The new captures and test output are in
`D:/hexapod-wsl-recovery/handoff-20261114`.

| Recovery trial | Result |
| --- | --- |
| Use current foot XY for a reachable lower stance target when the vertical correction saturates | All four routes finish. The original front-left and middle-left misses move to other swings. The earlier RIPPLE-to-WAVE route now finishes with four clearance misses. |
| Restrict that correction to a blocked paired release and an observed earlier plant | The original front-left miss stays. Later clearance regresses. |
| Allocate femur and tibia slew to faster receiver descent | Three shifted routes stop. Nominal completes. |
| Rate-limit the yaw pose at WAVE-to-TRIPOD to 1–3 rad/s | All three early RIPPLE-to-WAVE variants still cross the 0.25 m/s fusion envelope. |
| Vary the RIPPLE-to-WAVE blend between 390 and 480 ms | One setting clears the late TRIPOD-to-RIPPLE route. Every setting tested has a stop or clearance miss on another route. |

A matched replay then captured front-right's measured stance point
before it unloaded, kept its horizontal anchor, and ramped a
bounded vertical preload through front-left's release. The 4 mm
reach inset and final servo slew still applied. At 8 and 12 mm
preload, 274/274 scored swings cleared. At 12 mm, front-right
maintained manifold contact throughout the scored exchange, and
front-left lifted with the ordinary gate satisfied. The 5 mm
trial cleared that exchange but missed a later swing. The 2 mm
trial left the original miss and stopped on the fusion gate.
The named replay's leg and time interval are fixture parameters.

### Select continuing support early enough to act

The first live selection armed support retention even when the
forecast shortfall already existed at release. It fired at unrelated
exchanges and three of four routes stopped at the fusion velocity
boundary. The shortfall now serves two distinct decisions in the
trial. A current margin shortfall requires waiting for support. A
positive projected margin at release followed by a shortfall within
30 ms can justify preparing a still-planted support. The trial used
an 80–125 ms forecast lead to give the joint commands time to
respond before lift, with the same 12 mm preload, reach inset, and
servo rate limits.

The narrower trial selected front-right at 37.285 s without using
a route time or leg ID. The +40 ms TRIPOD-to-RIPPLE and nominal
routes cleared every scored swing. All four routes completed
12,000 steps with zero held or unsupported samples and maximum
penetration 2.07 mm. The earlier RIPPLE-to-WAVE case now completes
with a front-left miss. The later RIPPLE-to-WAVE case still has
one middle-left miss even though that leg was authorized to lift.
A preload comparison on the earlier shift stopped on fusion at
8 mm and retained the same front-left clearance miss at 10 and
14 mm. The integrated screen uses the 12 mm result.

The eight WAVE-to-TRIPOD timings also passed with 2,185 of
2,185 scored swings above 1 mm. The integrated option is
`HEXAPOD_NATIVE_WAVE_SUPPORT_RETENTION=1` alongside the gait
handoff and WAVE swing feasibility options. It holds a reachable
stance target before release and fades the request within 275 ms.
The ordinary live gate still decides whether each foot may lift.
The main server reproduced the candidate's full physics traces
on the named repair and the +50 ms WAVE-to-TRIPOD check. The
named route matched with the forecast trace disabled. With
support retention disabled it reproduced the original reference.
All six focused CTests passed.

An independent early-ascent trial used the direction of the
rate-limited target at a still-contacting foot with authorization
to lift. It cleared the original middle-left miss on the late
RIPPLE-to-WAVE route and created a rear-left miss at 0.804 mm.
The nominal route still cleared. The early-ascent change stays
in the replay experiment.

Capping the downward request in the first 8% of an authorized
swing cleared both shifted RIPPLE-to-WAVE routes. The +40 ms
TRIPOD-to-RIPPLE route gained six clearance misses and the
nominal route stopped at 39.335 s with a 0.261 m/s fusion estimate.
This correction also stays in the replay experiment. The next
screen should resolve the downward target at the individual
stance-to-swing handoff while retaining the support and landing
plans of the neighboring feet.

Windows ran out of space during replay. Eighty intermediate
Linux logs totaling 4.13 GB were archived to D: and verified
against the raw logs before removing the originals. The
manifest in `archived-linux-logs/manifest.tsv` maps their original
relative paths. Reference captures and score summaries remain in
the original evidence directory. Subsequent runs buffer logs in
memory during control and write them to D: after completion.

The live support-retention trial is under
`D:/hexapod-wsl-recovery/handoff-20261114/lookahead`.

The controller candidate must select a continuing contact while it
is still bearing load, find a reachable stance point, and check how
the change affects neighboring feet. Require measured touchdown and
the existing liftoff authorization before reserving the next flight.
Score the shifted routes and the eight WAVE-to-TRIPOD timings before
adopting it.

### Compare the two remaining RIPPLE-to-WAVE releases

On the +40 ms route, middle-left was authorized from its first swing
tick at 36.770 s. It crossed 1 mm of physical clearance at about
36.980 s, after the 75% phase boundary. At release, FK of the last
issued joint target was 27.0 mm below the leg's remembered contact
plane, the nominal apex was 3.2 mm below it, and the nominal landing
was 23.6 mm below it. The measured foot was at the plane. The
workspace projection made the emitted target shallower than the
unprojected plan. Carrying the issued pose into swing still carries
the stance preload with it.

The isolated replays kept the existing release gate and retimed only
this swing. Starting from issued FK, issued XY raised to the measured
foot height, and measured XYZ gave scored clearance of 0.272, 0.732,
and 0.460 mm respectively, versus 0.815 mm in the reference. The
first and third variants added later misses. Enabling the same
handoff on every qualifying release also regressed the nominal route.

The WSL profile limits joint commands to 4 rad/s in both directions.
An offline calculation initially used the built-in no-load limits.
Recomputed at 4 rad/s, a contact-relative 6 mm apex at the original
horizontal waypoint and a landing on the plane need at least 341 ms
by the trapezoidal profile. The available slot is 279 ms. The
6, 8, and 12 mm trials at the original horizontal waypoint all
finished with the reference score because none armed. Moving the
apex 60% of the way back toward the measured foot lets a 5 or 6 mm apex
fit in about 278 ms while leaving the landing XY unchanged. Three
fitted paths (4, 5, and 6 mm apex) executed at the named release and
completed all 12,000 samples. Scored peaks fell to 0.017, 0.024, and
0.095 mm. The last path added a later miss. In the reference the
emitted target reached 27 mm above the remembered plane at phase 0.46
while the physical sphere remained on the floor; clearance improved
only during descent. The 5 mm fitted path still commanded within 1 mm
of the plane at that phase because it spent the early part of the
slot moving from the loaded joint reference. The fit bounds command
travel. It does not guarantee time for the plant to follow.

A scoped stance-unload trial changed the command before release.
While middle-left was still planted and the measured support hull
allowed its departure, it ramped the stance command toward 3 mm
below the remembered plane and let the ordinary swing take over
at the scheduled edge. All three settings moved the last stance
target from −26.8 to −3.0 mm. Middle-left stayed within 1 mm of the
plane until its scheduled release, then crossed 1 mm at 36.880–36.890 s
rather than 36.980 s.

| Start before release | Middle-left clearance | Full route clearance |
| --- | ---: | --- |
| 40 ms | 7.57 mm | Every scored swing clears |
| 60 ms | 8.68 mm | Right-rear at 37.020 s misses with 0.34 mm |
| 80 ms | 9.72 mm | Every scored swing clears |

All three completed 12,000 steps with zero held or unsupported
samples. Reducing the late stance preload works at the original
release while leaving the swing trajectory intact. Sensitivity on
the following swing still needs to be addressed in an automatic
policy.

On the −40 ms route, front-right went from nearly touching at
38.760 s to 2.6 mm clear at front-left's scheduled release. It had
no normal load from before release until 39.200 s. Live exclusion
margin for front-left dropped from about +85 mm to −14 mm before
the swing and only recovered at about 39.220 s, beyond 80% of the
slot. The forecast at 38.765 s still assumed front-right would
remain in support. Its issued stance target already stood 9.8 mm
above the remembered contact point. Retaining support when both
planned and issued targets exceeded an 8 mm gap changed this
route, but fusion subsequently stopped at 39.275 s near 0.264 m/s.
It also added a clearance miss on the +40 ms route. This wider
retention trigger stays local to the replay.

A separate fixture-specific intervention anchored front-right to its
measured world XY from 38.700 to 38.960 s with a 25 ms ramp-in and a
75 ms fade-out. A 5 mm target depth cleared 273/273 completed swings
over the full route, including 14.7 mm on the original front-left
swing, with no held or unsupported samples. Targets 8 and 12 mm below
the plane also cleared the named swing, then stopped shortly after
39 s. The test identifies when and where retaining contact can help.
The sensitivity to the depth and the scripted timing preclude using
the intervention as a controller rule.

An automatic preview trial removed each eligible continuing support
from the forecast in turn. It selected a planted foot with recent
contact, reach reserve and an issued target rising above the floor
only when leaving that foot out predicted a near-release shortfall.
It found front-right on the −40 ms route 153 ms ahead of front-left's
release, and front-left cleared 14.7 mm. That run stopped at 39.270 s.
It also armed on the +40 ms route, which stopped at 39.090 s.
The nominal route completed and cleared every scored swing.
Identifying the missing support is useful. Retaining it with a fixed
preload and expiry displaced the problem into the next transition,
so this selector and action were reverted. A faster preview and
wider lead window armed 15 ms earlier on the −40 ms route, still
10 ms after the passing fixture. The route again stopped during the
transition. The +40 ms, nominal, and shifted TRIPOD-to-RIPPLE routes
completed, but the +40 ms route added a rear-left clearance miss.

At 38.800 s the passing 5 mm fixture carried about 2.84 N on
front-right. The 8 and 12 mm variants carried 3.99 and 4.49 N there,
with less load on front-left. Before the fusion stops, planar speed
from the raw state exceeded the 0.25 m/s envelope. A measured foot
remaining on the ground can support the outgoing leg and still
change the load transfer through the gait transition. In the passing run, middle-left supplied about 6.9 N
of braking force along the simulator's Z axis at 39.265 s. In the
8 mm run that foot supplied only 1.6 N, and front-left and rear-right
were still accelerating the body in reverse. Plan and score the
second contact exchange together with retaining front-right, using
the same fusion envelope.

### Retain pre-release unload as a simulation opt-in

The controller now accepts `HEXAPOD_NATIVE_WAVE_STANCE_UNLOAD=1`
with the existing simulation gait handoff and WAVE swing feasibility
options. It requires observed contact, positive live liftoff
authorization, a reach-limited stance target at least 20 mm below the
remembered plane, and a nominal swing apex no higher than that plane.
It starts within two servo time constants of the scheduled release.
While the contact remains authorized and observed, a 25 ms ramp eases
the reachable target toward 3 mm below the remembered plane. The
existing reach projection, final servo rate limit, and liftoff
authorization still govern the resulting motion. The controller
clears its pending unload on contact or authorization loss, exit from
stance, and reset.

The integrated server cleared 273/273 swings on the +40 ms
RIPPLE-to-WAVE route. Middle-left reached 7.40 mm in the scored
window, up from 0.815 mm. Reverse collection rose from 84.79% to
85.01%, and the following strafe rose from 98.00% to 100.14%.
The captured integrated replay matched the experiment's 12,000
physics samples and reproduced them with the foothold trace off.
Disabling the option matched all 12,000 reference samples.

The nominal, shifted TRIPOD-to-RIPPLE, and −40 ms RIPPLE-to-WAVE
routes matched their existing physics traces in the trial.
Across the eight WAVE-to-TRIPOD timings, all 2,184 scored swings
cleared. The reference recorded 2,185. Every route completed with
zero held or unsupported states, and worst penetration was 1.25 mm.
All six rebuilt focused CTests passed.

With stance unload alone, the simulated −40 ms route still has the
front-left clearance miss. The paired support trial below coordinates
the following TRIPOD contacts with retaining front-right for the WAVE
exchange. Stance unload remains a default-off simulation option.

Evidence includes the matched patches, commands, activation logs,
safety counts and scored swings under
`D:/hexapod-wsl-recovery/handoff-20261114` in `early-support`,
`swing-waypoints-fit`, `pre-release-unload`, `critical-support`,
`critical-support-earlier`, and `pre-release-unload-auto`.

### Pair the retained WAVE support with the first TRIPOD load transfer

The −40 ms route's front-left foot touches down at 39.130 s after
the automatic front-right retention. Normal load on middle-left
falls from 5.65 N at 39.125 s to 0.36 N at 39.135 s while its gait
phase remains stance. By 39.265 s, middle-left applies about 1.7 N
of braking force along simulator Z versus 6.9 N in the passing
scripted front-right retention. The automatic run reaches 0.254 m/s
in raw planar speed, beyond the existing fusion envelope.

A matched replay kept the automatic front-right selection and
changed only the reachable middle-left stance target for the next
exchange. The command ramped in for 30 ms starting at 39.135 s and
faded over the last 60 ms of a 200 ms window. The vertical-only
variants kept the planned XY path.

| Middle-left target adjustment | Result | Raw planar peak, 38.9–39.6 s |
| --- | --- | ---: |
| 2 mm down | Fusion stop at 39.275 s | 0.251 m/s |
| 4 mm down | 273/273 scored swings clear | 0.192 m/s |
| 6 mm down | 273/273 scored swings clear | 0.162 m/s |
| 4 mm down with a fixed horizontal anchor | Fusion stop at 39.255 s | 0.255 m/s |

Both passing replays completed 12,000 samples with zero held or
unsupported states. Peak penetration was 1.16 mm at 4 mm and
1.54 mm at 6 mm. Front-left cleared 14.9 mm with each adjustment.
The four counterscreens used the same saved geometry and solver
limits. The tested times and leg are fixture parameters. The
automatic follow-up uses the retained-support reservation, then
requires observed return of its outgoing leg before selecting
a continuing stance foot for the next load transfer.

The automatic rule found front-right during WAVE and selected
middle-left after observed front-left return at 39.145 s. The
4 and 6 mm settings both cleared the −40 ms route with 273/273
scored swings. The 6 mm setting gave more speed headroom through
the handoff (0.164 m/s versus 0.193 m/s at 4 mm). It also cleared
the +40 ms and nominal routes with stance unload enabled,
the shifted TRIPOD-to-RIPPLE route, and all seven other tested
WAVE-to-TRIPOD offsets. The −40 ms route collected 81.39% of
commanded reverse displacement and 99.54% of the ensuing strafe.

The wide preview tests whether omitting a continuing support
would cause a shortfall near release. It uses a still-planted
foot with an upward issued command and reach reserve. The
following TRIPOD action selects the nearest planted same-side
neighbor of the returning foot, excluding the retained foot and
requiring 200 ms of scheduled stance. It preserves the planned
horizontal stroke and changes the foot target along world
vertical through the existing reach projection.

The 6 mm rule is available as `HEXAPOD_NATIVE_WAVE_PAIRED_HANDOFF=1`
alongside the existing native simulation gait handoff, WAVE support
retention and swing feasibility options. It is off by default.
The matched screens kept `HEXAPOD_NATIVE_WAVE_STANCE_UNLOAD=1`
enabled so the +40 ms repair was present in the comparison.
The integrated server reproduced all 12,000 experimental physics
records on each named route. Both completed with zero held or
unsupported samples. Turning off the foothold trace reproduced
the enabled −40 ms run. Turning off the new option reproduced
the earlier −40 ms baseline. All six focused server CTests passed.

An additional −20 ms RIPPLE-to-WAVE route cleared all scored
swings with the option enabled. Its reference completed with
one front-left miss. The −60 ms route stopped at 39.360 s in
both modes and reproduced its physics trace byte for byte.
The selector did not arm on that route. It still has an early
middle-right clearance miss at 30.390 s (0.885 mm), and front-left
later pushes the raw planar speed past the fusion envelope.
These are outside the qualified timing set.

The paired captures, patches, activation logs and score summaries
are under `D:/hexapod-wsl-recovery/handoff-20261114` in
`paired-tripod-brake` and `paired-tripod-auto`.

### Separate the two −60 ms transition failures

The early miss is middle-right's swing at 30.390 s. The controller
held stance with a negative exclusion margin until approximately
30.475 s, and the outgoing foot still carried 5.77 N at 30.490 s.
Rear-right had entered planned stance by 30.280 s but remained
24 mm above the physical floor at 30.405 s. Its stance command
was still several millimetres above the remembered contact plane.
Front-left was also airborne. The middle-right swing only crossed
1 mm physical clearance after the scored middle half. The actual
support gate remains the authority over liftoff.

The later stop begins on a different exchange. Front-left first
loads at about 39.280 s. Its contact is confirmed by 39.300 s,
while both the scheduled phase and controller still use swing
kinematics. Through 39.350 s, the swing target continues to move
in XY and the foot pushes along the reverse direction. At the
same time middle-left loses load. The earlier paired policy
requires a WAVE reservation and a scheduled stance return.
Neither condition is present on this trace.

In the fixture, preserving front-left's measured horizontal ground
point from confirmed contact at 39.295 s reduced peak speed in the
39.2–39.6 s exchange from 0.257 to 0.136 m/s. The 60-second route
completed with no held or unsupported samples. The early middle-right
miss stayed at 0.885 mm. Lowering middle-left 4 or 6 mm only delayed
the speed stop to 39.375 or 39.400 s respectively. This time the
useful intervention was to remove front-left's remaining horizontal
swing after verified contact.

The integrated 550 ms TRIPOD touchdown capture looks for a leg that
was observed airborne and then confirmed contact in late swing. It
holds the measured world XY for up to 180 ms when the horizontal
tracking error exceeds what the configured coxa rate can cover in
two servo time constants. Front-left exceeded that band by a wide
margin (109 mm of horizontal error in the trial).
`HEXAPOD_NATIVE_TRIPOD_TOUCHDOWN_ANCHOR=1` enables the rule with the
existing native simulation gait handoff. It is off by default. The
integrated run completed 12,000 samples with zero held or unsupported
samples. Its foothold trace off repeat matched all physics records.
Disabling the option matched the original stopping replay. The earlier
−40 ms repair also reproduced its original trace with the option enabled.
All six focused server CTests passed after rebuilding.

Lowering rear-right's already-planned stance target toward 8 and
14 mm below the remembered plane left middle-right at 0.812 and
0.794 mm. The 8 mm replay finished with additional misses and the
14 mm run stopped during WAVE. Before that correction, rear-right's
requested apex exceeded 70 mm, its measured gap was about 60 mm as
the schedule moved to stance, and it then spent most of the early
support window in descent. A swing-height cap applied before that
peak isolated the same receiver. Two fixture caps, 26 and 34 mm,
combined with the automatic TRIPOD anchor, cleared every scored swing.
The 23 and 30 mm caps had later failures. Applying the cap to every
flight inherited from RIPPLE also created later misses despite clearing
the original middle-right swing.

The next rule selects the most recent swing already in progress as
RIPPLE hands off to WAVE. It estimates elapsed swing time from the
phase and current duration. It applies while the foot remains in
flight and the estimated swing age plus the next command interval
fits inside one servo time constant. The current profile gives a
40 ms time constant and a 5 ms command interval.
At the first crossing above the contact-relative limit after phase 0.36,
a 25 ms ramp reduces the vertical target through the existing reach
projection. The ordinary joint slew and measured liftoff gate remain
in force. The youngest swing was 29.9 ms old on this route. On the
already-passing shifted TRIPOD-to-RIPPLE route, it was 38.5 ms old.
The first rule counted the swing age alone, armed there and added
five later misses. Reserving the next command interval keeps that
route outside the adjustment window.

`HEXAPOD_NATIVE_WAVE_INHERITED_SWING_LIMIT=1` enables that rule with
the native simulation gait handoff and WAVE swing feasibility. It is
off by default. The selected 26 mm limit provided 9.41 mm of scored
middle-right clearance on the −60 ms route. The prior peak was 0.885 mm.
Rear-right first carried load at 30.425 s versus 30.515 s. With the
TRIPOD touchdown anchor also enabled, the 39.2–39.6 s peak fell from
0.257 to 0.119 m/s and the full trace cleared every scored swing.
The 26 mm change altered later contact timing enough that the
touchdown anchor stayed idle on this replay. Its separate
receiver-limit-off replay established the braking improvement
on the original late-touchdown sequence.

The final −60 ms run cleared 271/271 scored swings over 12,000
steps. Its physics trace matched the selected trial, including
with foothold tracing disabled. The shifted TRIPOD-to-RIPPLE run
also matched its previously passing trace after the command-interval
guard was added. The −40, −20, and +40 ms routes and all eight
WAVE-to-TRIPOD timings cleared their scored swings. The nominal
parallel run stopped on a dispatch error after 6,411 physics samples
identical to the reference. The standalone repeat completed and
matched the full reference. There were zero held or unsupported
states in the completed replays. All six focused CTests passed on
the final build.

The comparison logs, patches and score summaries are stored under
`D:/hexapod-wsl-recovery/handoff-20261114` in
`early-and-late-touchdown`, `handoff-contact-timing`,
`wave-inherited-receiver` and `wave-young-receiver`.

### Repository gait-handoff qualification (2026-11-15)

Run the recorded routes from the repository root after building the
server and Pinocchio simulator. The runner generates the existing
timing variants from the long-walk scenario. The extended suite
adds three neighboring timings and a 22-second walk/stand/restart
scenario with direction changes.

```bash
python3 scripts/qualify_gait_handoffs.py --extended --jobs 2 \
  --output /tmp/hexapod-handoff-qualification
```

Each case records the profile and resolved scenario, with a JSON report
for completed-swing clearance, mid-swing load time, time to 1 mm clearance,
raw speed during the 600 ms after each gait change, and command-aligned
displacement from body-frame velocity telemetry. The screen requires
full lockstep completion, the simulation-only control authority and 2 ms
sample age, zero held or unsupported solver samples, penetration below
3 mm, more than 1 mm of clearance in the middle half of every scored
swing, and more than 70% command-aligned progress in each walking segment.
It keeps compressed logs for failures and optionally for passes. Speed
through an exchange is reported directly, and the existing fusion speed
gate continues to govern the scenario.

The controller trace now emits the physics sample sequence it consumed.
At the first walk tick, intent timestamp 4,007,000 µs, it consumed
sequence 601. The historical scorer would have paired it with sequence
603. Reading 10 ms ahead could attribute physical clearance from a later
phase to the scored window. The new runner joins by sample ID, checks the
lockstep clock and complete trace coverage, and scores the physical sample
the controller observed. This explains why some prior clearance counts
change with the same physics.

| Route or family | Synchronized score |
| --- | --- |
| RIPPLE-to-WAVE −60, −40, −20, +40 ms | Each passes. The −60 ms route clears 271/271. |
| Shifted TRIPOD-to-RIPPLE +40 ms | 274/274, passes. |
| Nominal and seven WAVE-to-TRIPOD timing shifts | Each completes with the same middle-left miss at 38.290 s (0.821 mm) before the changed command. |
| RIPPLE-to-WAVE +50 ms | 275/275, passes. |
| RIPPLE-to-WAVE −50 ms | 271/272. Middle-right peaks at 0.016 mm on the swing starting at 30.370 s. |
| RIPPLE-to-WAVE −70 ms | Stops at 39.245 s. Raw planar speed is 0.253 m/s and the existing fusion gate rejects the state. Four scored swings miss before the stop. |
| Stop–restart and direction changes | 65/67. Front-right peaks at 0.144 and 0.010 mm. Each walking segment exceeds 70% progress. |

The nominal 0.821 mm miss and both short-route misses reproduce with
the four transfer corrections disabled. The nominal leg is authorized
to lift and starts roughly 22 mm below its remembered plane in command
space. It crosses 1 mm physically 195 ms into the swing, outside the
scored window. Raising the stance-unload trigger's permitted nominal
apex by 12 or 18 mm also armed earlier unrelated releases. Both variants
stopped at 37.665 s on planar speed. Neither change stays in the
controller. Front-right's burst misses involve support holds. The first
starts around the RIPPLE-to-WAVE exchange at 7 s. The second returns
to stance kinematics briefly and resumes with about 177 ms left, below
the roughly 267 ms nominal trapezoidal command travel bound.

Nine focused server CTests passed. The extended simulation suite has
six passing routes out of 17, with 16 routes completing. Keep the
handoff settings scoped to the simulation experiment. The option set
does not meet the qualification gate for promotion. Comparison evidence
is in `D:/hexapod-wsl-recovery/handoff-20261114` under
`qualification-extended`, `qualification-reference`,
`qualification-70-early-confirm`, and `qualification-preload-response`.

### Swing reserve through stance release and gait handoff (2026-11-15)

The simulation-only option `HEXAPOD_NATIVE_WAVE_SWING_RESERVE=1`
extends the existing handoff screen in two places.

- **Preloaded stance exit.** The nominal middle-left foot could satisfy the
  support gate while its command was still 21 mm below the remembered contact
  plane. An actuator travel bound put the apex and landing at 273 ms in a
  211 ms slot. The existing unload ramp may now also start within one servo
  response time of planned liftoff when the predicted apex is above the plane
  by less than 20 mm, the joint path exceeds the slot by more than one
  response time, and ascent plus that response time exceeds half the slot.
  It uses the emitted joint command, reachable apex and landing IK, and the
  existing command slew. The same support and contact checks guard the ramp.
- **Inherited support hold.** In the first restart failure, front-right was
  already scheduled to swing in RIPPLE but still held for support. The
  RIPPLE-to-WAVE phase remap slowed and then briefly reversed its ascent.
  The bounded phase floor starts on the actual release and counts from the
  first command interval. It applies only to the holds carried into WAVE,
  while the release is authorized, through the first 375 ms of the handoff.
  The experimental clock duration is 405 ms and its floor ends at phase
  0.72. The normal contact response still handles touchdown.

| Gate | Preceding screen | Swing reserve |
| --- | --- | --- |
| Nominal | 273/274 swings, middle-left peaks at 0.821 mm | 273/273, same swing peaks at 7.03 mm and clears 1 mm after 115 ms instead of 195 ms |
| Stop–restart | 65/67 swings, front-right peaks at 0.144 and 0.010 mm | 67/67, corresponding swings peak at 7.79 and 9.45 mm, each walking segment reaches at least 79.9% of command |
| RIPPLE-to-WAVE −50 ms | 271/272, middle-right peaks at 0.016 mm | 271/272, same miss |
| RIPPLE-to-WAVE −70 ms | Stops at 39.245 s on the fusion speed gate, four clearance misses | Stops at 39.220 s on the same gate, two misses at 0.923 and 0.014 mm |

The extended screen moved from 6/17 to 15/17 passing with 16 full routes.
All previously passing timings and all eight nominal WAVE-to-TRIPOD
timings pass. Across 192,245 physics steps there were no held or unsupported
samples. Peak penetration was 2.051 mm. All nine focused server CTests
passed. Qualification uses the unchanged clearance, progress, and state
gates. The option stays default-off. The same-binary comparison reproduced all
three original clearance misses with the option off. Pass
`--without-swing-reserve --case nominal --case bursts` to the runner to
repeat the preceding screen on the same binary.

An apex test without the clearance reserve also triggered on an earlier
front-left stance in the −40 ms route and introduced a miss. Clock variants
with 385–420 ms duration and no first-interval advance improved the first
burst but produced later misses. A clock derived from the changing swing
slot skipped the middle phase of a later swing, which the runner now
records as a clearance miss. The runner also waits for the simulator UDP
bind before starting the server, after a parallel launch hit ConfigAck
timeouts.

The −50 ms middle-right leg spends 85 ms in stance after scheduled release.
At actual release the nominal swing is already at phase 0.403. Reusing its
measured XY as the delayed swing origin raised its clearance to 1.101 mm,
but introduced later misses and a WAVE-to-TRIPOD speed rejection. Changing
ascent easing or reducing early horizontal travel did not clear the original
swing. In the −70 ms route, front-left can remain heavily loaded in contact
while TRIPOD asks it to swing with roughly 150–200 mm of horizontal tracking
error. Friction from that leg is aligned with the rising chassis velocity
through much of the burst. Anchoring that single foot postponed the speed
rejection to 39.440 s in two trials. Extending the existing bound on
opposing longitudinal feedback shifted it by only one 5 ms tick. These
trials do not qualify as fixes.

The logs and summaries are under
`D:/hexapod-wsl-recovery/handoff-20261114` in
`qualification-swing-reserve`, `qualification-without-swing-reserve`,
`nominal-short-reserve-20261115`, `nominal-and-burst-20261115`,
`released-late-20261115`, `delayed-measured-origin-20261115`,
`inherited-grounded-swing-20261115` and `handoff-opposing-feedback-20261115`.

### Held WAVE release clock (2026-11-15)

A synchronized replay identified a second release path. At −50 ms,
middle-right's ordinary stance hold expired 85 ms into the planned swing
while the live support decision was still negative. The measured
support margin on that tick was −10.2 mm and the leg carried 6.24 N.
The two returning feet were about 8 and 13 mm above the floor.
The support check did not clear until roughly 60 ms later. A swing left
with the original phase deadline spent most of its useful ascent in contact.
The −70 ms route also contained an early unsafe release with the same shape.
It later failed at WAVE-to-TRIPOD, several seconds after this exchange.

The opt-in `HEXAPOD_NATIVE_WAVE_RELEASE_CLOCK=1` holds an eligible foot in
stance after the ordinary hold window expires. It can start a fresh
per-leg swing clock on a positive live support decision, within an 80 ms
wait budget. An expired wait keeps the foot planted until its next
scheduled stance or observed contact loss. The experimental trigger
only admits during the first 800 ms of RIPPLE-to-WAVE, at duty ≥ 0.768.
It requires at least 120 ms left in the original swing while blending
and 142 ms at duty ≥ 0.80. These bounds were selected from the timing
screen. The new slot rounds the available time up to a command interval
and reserves one extra interval. The other legs retain their original
phases and lift decisions.

| Route | Swing reserve only | Held release clock |
| --- | --- | --- |
| RIPPLE-to-WAVE −50 ms | 271/272 swings, middle-right peak 0.016 mm | 272/272, same leg reaches 4.09 mm and the first swing command is authorized |
| RIPPLE-to-WAVE −70 ms | Stops at 39.220 s, 190/192 swings | Completes, 272/272, middle-right reaches 10.18 mm |
| RIPPLE-to-WAVE −45 ms, neighboring check | Stops at 39.380 s, four clearance misses | Completes with two clearance misses at 0.755 and 0.767 mm |
| RIPPLE-to-WAVE −55, −65 and −75 ms, neighboring checks | −55 completes with two misses. −65 and −75 stop on the existing speed gate. | All three have identical physics traces to the preceding screen. |

The rebuilt server passed all 17 routes and all 4,438 scored swings in
the original extended cohort. There were zero held or unsupported samples
in 196,400 physics steps and peak penetration was 2.051 mm. All nine
focused server CTests passed. The same-binary −45 ms repeat reproduced
the completion and two misses from the prototype.

Advancing the returning feet alone did not resolve −50 ms. At the same
incident, a scoped 150 ms clock cleared the route, a 200 ms clock moved
the clearance misses to later swings, and a 250 ms clock stopped on speed.
Applying the policy across all early WAVE holds cleared both named
offsets but regressed −40 and −60 ms. Moving the trigger later in the
blend and checking the original travel reserve protected those routes.
A vertical-only intervention at the later −70 ms gait change also
prevented the overspeed while leaving three clearance misses. The passing
clock trial instead changed the earlier support exchange. The late
interaction is sensitive to the opening support state. Extending the
clock to the whole WAVE interval raised the late −55 ms foot's clearance
only from 0.014 to 0.238 mm and added a later miss. The −75 ms and nominal
traces were identical to the bounded-clock result. The window stays bounded.

The extended runner reports each completed swing's time in stance
kinematics and the support decision, phase and sampled load at the
first swing command. An offline comparison reproduced the original
clearance scores with those fields enabled. The fit and its limits
are reproducible with the two modes below.

```bash
python3 scripts/qualify_gait_handoffs.py --extended --release-clock \
  --output /tmp/hexapod-handoff-release-clock
python3 scripts/qualify_gait_handoffs.py --extended \
  --output /tmp/hexapod-handoff-preceding
```

The option remains simulation-only and default-off. Artifacts are stored
in `D:/hexapod-wsl-recovery/handoff-20261114/release-ownership-20261116`.
Select the additional timings by name with `--case ripple-wave-45-early`,
`--case ripple-wave-55-early`, `--case ripple-wave-65-early`, and
`--case ripple-wave-75-early`. The qualification cohort still has 17 routes.

### Measured travel, launch preload and late touchdown (2026-11-16)

The release audit reports three additional bounds in
`wave-swing-feasibility`. They are the directional travel time to the
nominal apex from the issued and measured joint positions, and the whole
trapezoidal slot from the measured position. The measured-position bounds
use the same command-rate limits for comparison. They exclude contact
force, body motion and initial joint velocity. The travel audit does not
choose or change the transmitted target.

| Authorized release | Available slot | Issued / measured travel to apex | Issued / measured full slot |
| --- | ---: | ---: | ---: |
| −45 ms front-right at 38.130 s | 210 ms | 203 / 302 ms | 743 / 865 ms |
| −55 ms front-left at 36.175 s | 222 ms | 155 / 140 ms | 430 / 412 ms |
| −65 ms front-right at 38.165 s | 230 ms | 253 / 209 ms | 741 / 688 ms |
| −65 ms middle-left at 38.375 s | 238 ms | 85 / 71 ms | 244 / 227 ms |
| −75 ms front-left at 38.900 s | 197 ms | 288 / 226 ms | 638 / 552 ms |

A separate offline audit initialized the joint state at release, replayed
the recorded Cartesian targets through IK and the configured joint slew,
then integrated the unloaded servo model. It reused the recorded body
height changes and froze the release orientation. The two front-right
failures still could not lift in that model. Their predicted middle-window
peaks relative to the remembered plane were −14.3 and −6.0 mm. The other
sampled late misses were predicted above the plane. This explains why
admitting a swing by a nominal joint-travel bound or an unloaded clearance
prediction cannot establish lift. At −65 ms, middle-left even has a
measured-position bound below the available slot and still drags.

| Scoped trial | Outcome |
| --- | --- |
| Choose a shorter trapezoidal path from the issued position, screen from measured joints | Clears the initial −65 ms front-right swing and prevents the speed stop. Four later swings miss. The −45 ms trial fails clearance. A broad trigger causes additional misses and an earlier abort. |
| Seed the planned swing with the measured foot XY and preserve that plan | −45 ms completes with one miss, at 0.404 mm. −65 ms still stops on speed. Seeding without persisting the plan was overwritten by normal replanning and is excluded from this comparison. |
| Earlier vertical clearance while preserving nominal XY | Scoped −55 ms and −65 ms both complete at 272/272. The −65 ms result changes an earlier front-left swing and the later support sequence. −45 ms completes with one miss, at 0.515 mm. |
| Add authorized stance preload relief before the −45 ms front-right swing | All three scope trials pass. At 40, 65 and 80 ms lead, the original front-right swing clears 3.19, 3.74 and 4.85 mm respectively. The scope kept the same live lift authorization. |
| Fresh 150 or 170 ms slot on the already-authorized late −75 ms release | Clears every swing before the respective speed stops at 39.250 and 39.640 s. A 190 ms slot also misses clearance. |
| 170 ms slot plus a short measured-XY anchor on the newly grounded rear-left foot | −75 ms completes at 273/273, peak 0.244 m/s. Anchoring middle-right alone prevents the stop with one clearance miss. Anchoring both completes at 272/272. |

In the −75 ms 170 ms slot, rear-left became scheduled stance at 39.460 s
and actually touched down at 39.500 s. The current TRIPOD anchor captures
only before scheduled stance. Its horizontal tracking error grew from
roughly 39 to 57 mm after touchdown. Later the rear-left and middle-right
feet both applied friction along the rising chassis velocity while the
other supports supplied little braking. The scoped world anchor removes
the late target push while the stance reference catches up.

The adaptive ascent trials required a measured nominal ascent that
exceeded the early budget and an issued path that could reach a lower
nearby apex. Applying that rule across the route regressed −45 and −65 ms,
with or without the extra stance preload trigger. The −45, −55 and −65 ms
passes therefore stay in replay experiments. The audit-only build passed
the original 17 routes with identical physics traces. A travel-aware
preload trigger found the −45 ms front-right release without a timestamp
or leg filter. By itself it produced only 0.127 mm of clearance and the
route stopped on speed. It also added a miss at −55 ms. This rules out
selecting the preload change on the travel bound alone.

The general −75 ms trial pairs two observed events. With the existing
release-clock option, an authorized foot that has just left a support hold
in settled WAVE can start a fresh slot after the opening 800 ms window.
The trial requires phase travel equivalent to at least 1.5 servo response
times and three to four response times remaining. It adds half a response
time to the remaining slot and rounds up to the next control interval.
The bounds were selected from the replay comparisons. Trials without
the upper bound retimed an unrelated −75 ms hold and stopped on speed.
Applying the same policy in the opening window also added two misses to
−55 ms, so the two release policies have disjoint admission windows.
In the −75 ms route the selected foot had 148.1 ms left and received
170 ms.

The same option allows the existing WAVE-to-TRIPOD touchdown anchor to
capture an observed return in the first fifth of scheduled stance. Its
horizontal tracking band is three quarters of the existing late-swing
band for this early-stance case. Flight and live contact are still
required. At −75 ms, rear-left is captured at 39.500 s with a horizontal
error of 39.1 mm. The combined candidate completes at 273/273 without
time or leg selectors. Its peak planar speed is 0.244 m/s and its
lowest command-aligned progress is 82.2%.

The final server passed 18 of 21 routes, including the full original
17-case cohort and −75 ms. The passing routes cleared 4,709/4,709
swings, with 2.070 mm peak penetration. There were zero held or
unsupported samples across all 240,217 steps. Nine focused server
CTests passed. The −45 ms and −65 ms physics traces match the preceding
screen exactly. The −55 ms run has the same two clearance misses
before the touchdown adjustment acts. The native simulation option
stays default-off.

Artifacts are in
`D:/hexapod-wsl-recovery/handoff-20261114/swing-ready-20261116`.
This includes the two offline probes, the short-path and measured-origin
trials, and the paired clock and touchdown trials. Neighbors can be
replayed from the repository root using `--release-clock` and the named
`--case` entries above.

### Two-exchange receiver selection (2026-11-16)

The preview trace now reports issued and measured travel to the scheduled
arrival target separately from travel to the later release pose. For the
shared landing candidate, `shared_landing_coverage_delta_s` reports the
change in time to the first support shortfall in each upcoming exchange.
It substitutes only that receiver's proposed world point, recomputes
both support intervals, and keeps the same body forecast and joint rate
limits. Zero means no extension of the continuous support interval.
The controller uses these extra fields for trace diagnostics.

The −45 ms front-right snapshot predicts a positive 60 mm support margin
at release and an immediate shortfall at the next release. The next
receiver is rear-left. At the 38.115 s preview its planned contact is about
27 ms away, while the issued command needs about 51 ms to reach the later
release pose. Measured joints need about 19 ms to reach that pose. At the actual planned touchdown point the travel
pair is 35 and 39 ms, so both exceed the 27 ms deadline. The existing
3 and 9 mm shared landing proposals add zero predicted support time to
both windows in the two sampled forecasts. At the earlier front-left
release in −55 ms and −65 ms, the next receiver is
rear-right and both joint states have substantial travel left. The preview
census also finds this pattern in passing routes. A positive current margin,
a shortfall later in the first swing, and a gap at the second release do
not by themselves identify a useful intervention.

A bounded trial used that pattern to select a vertical-first swing while
preserving the nominal horizontal waypoint. It cleared −45 and −65 ms
without a replay time or a leg filter. Broad enrollment regressed nominal.
A receiver-gap and travel guard preserved nominal and the two improved
routes in the first screen. Restricting the trial to one intervention
also preserved them. Both versions cleared every scored swing in −55 ms
before an overspeed around 39.34–39.38 s.

The −55 ms front-left foot had landed and was carrying about 4–5 N. Its
180 ms world-XY anchor applied through early stance. At expiry the command
returned to the old stance latch and horizontal error jumped from 2 to
156 mm over the next 20 ms. The loaded foot then contributed around
26 mN·s per step along the accelerating chassis velocity. The stance
command needs to inherit the anchored coordinate when it takes over.

A counterfactual landing search tested up to 12 mm of shift and required
a forecast improvement in at least one exchange without shortening the
other. In the sampled runs it found no qualifying shift before the three
named failures. It accepted a 6 mm inward shift on nominal because it
extended the first predicted support interval by 51 ms. The following
exchange gained zero and the actual route stopped on speed. A positive
single-window delta is insufficient evidence to change a receiving target.

Copying the anchored position into the stance latch postponed the
−55 ms stop from 39.340 to 40.215 s. The first front-left burst
disappeared and rear-right supplied the later accelerating impulse.
Partial latch updates and smooth expiry fades did not remove the early
stop. Keeping the full latch update on its own also introduced a
clearance miss in previously passing −40 ms. Those changes stay in the
replay experiments.

The selected ascent policy uses a 20–75 ms preview of the first
authorized release, with at least 20 mm of continuing support margin
and at least 35 ms before its predicted shortfall. It requires a second
shortfall within 10 ms of the following release and a nominal travel
bound above 2.5 swing slots. The pending receiver must have at least a
10 mm observed gap. For a reachable receiver, the second release needs a
positive continuing margin and projected travel to that release pose
can overrun scheduled contact by at most 60 ms. An unreachable receiver
is handled as a missing foothold in the forecast. This uses the same
live support authorization and applies the vertical lift in the opening
part of the swing. The experimental bounds came from the timing replays.

This excludes the early −55 ms intervention that moved the two
clearance misses into a later speed stop. The 20 ms minimum lead also
excludes a late candidate in the previously passing −75 ms route.
With the existing native release-clock option, the bounded candidate
passes both −45 ms and −65 ms without scoped time or leg selectors.

At −55 ms the observed rear-right receiver first carried measurable
load around 36.300 s, roughly 110 ms after the planned touchdown.
It averaged 0.132 N from 36.300 to 36.420 s. In scoped paired trials,
advancing its descent together with the earlier front-left lift held
the route below the speed gate and cleared the original miss. Rear-right
briefly reached 1.97 N and its mean rose to 0.197 N over that interval.
Both trials completed at 270/272 with later misses on rear-left and
front-right. The paired descent stays in replay experiments pending
a way to establish sustained support.

The rebuilt server passed 20 of the 21 replay routes, preserving all 18
previous passes. The passing routes cleared 5,255 of 5,255 scored swings.
The remaining route, RIPPLE to WAVE at 55 ms early, finished with 271 of
273 swings cleared and failed the clearance gate. Across all 244,400
physics samples, there were zero held or unsupported states and peak
penetration was 2.07 mm. All nine focused CTests passed.

Artifacts are in `D:/hexapod-wsl-recovery/handoff-20261114/two-exchange-20261116`.

### Late receiver and touchdown ownership (2026-11-16)

The rear-right contact was confirmed at about 36.305 s in −55 ms,
yet the observed foot continued sliding. At the first preview after
contact, FK and body motion estimated 40 mm/s of planar movement.
The foothold was already 6.7 mm outside the inset at the next release.
The physical trace shows a mean load of 0.132 N from 36.300 to
36.420 s. Contact age alone would have classified that foot as ready
well before it carried useful weight. The preview now reports
`observed_planar_speed_mps` from measured joint rates and body motion
alongside contact age and reach margin. All five traces in the
audit-only comparison had identical physics digests.

Extra receiver preload, an inward shift, and a fixed receiving XY
anchor all produced a later speed stop after the scoped initial lift.
A fresh swing clock that waited for live authorization at the second
baseline miss preserved −75 ms and nominal. It moved the −55 ms
clearance misses to other feet. The retained policy therefore uses
the two-exchange forecast and keeps the live authorization in charge.

The old passing −55 ms trace and the same scoped lifts on the current
server first diverged at 39.025 s. Just before that sample, the new
early-stance anchor captured a foot with 162 mm of target error. At
the 180 ms expiry the loaded foot accelerated the chassis. A 60 mm
capture bound alone rejected that first observation. It still
accepted the same foot at 59 mm, 185 ms later, and moved the failure
to another swing. Evaluate a bounded early-stance correction once
at the observed touchdown following flight. The existing capture
during late swing retains its original behavior.

In the −55 ms replay, the prior large early-lift trial also changed
two later WAVE releases. Removing the second or the final lift led
to a speed stop. Removing the intervening third lift still passed.
The new preview sequence selects the initial lift when both measured
and issued joints need more than 20 ms beyond the scheduled arrival
time even though the receiving foothold is reachable. The initial
release has a continuing reserve, and the later one does not. Once
that lift is authorized, subsequent corrections require a forecast
loss of reserve within two ticks of their release and no continuing
margin for the following release. Existing minimum support margin,
slot and live authorization checks still apply. The recovery state
clears when the WAVE preview is disabled or its clock resets.

The unscoped prototype passed −55 ms at 272/272, and preserved
nominal, −45 ms, −65 ms and −75 ms at 273/273 each. The 60 mm
early-stance anchor bound is part of the simulation experiment.

The rebuilt server passed all 21 routes and cleared 5,527 of 5,527
scored swings. The −55 ms route cleared 272 of 272, with a worst
middle-window peak of 1.19 mm and lowest command-aligned progress of
83.5%. Turning off the exchange trace reproduced its physics digest.
The −20 and −40 ms routes also changed and retained their clearance
and progress margins. The other 18 physics digests match the previous
build. Across 244,400 samples, peak penetration was 2.07 mm, with
zero held or unsupported samples. All nine focused CTests passed.

Artifacts are in `D:/hexapod-wsl-recovery/handoff-20261114/load-transfer-20261116`.

### Shared landing reference at stance entry (2026-11-16)

The first scope was the middle-right WAVE landing at 35.305 s in
the −55 ms RIPPLE-to-WAVE route. The existing stance target jumped
43.93 mm from the previous controller target in one 5 ms tick.
The previous issued joints still represented the last swing target.
The joint slew limiter cut the resulting bus step to 0.020 rad,
leaving a large unserved Cartesian demand at contact.

The trial seeded stance from FK of the previous issued joints. It
captured the world-XY difference to the observed landing once and
integrated that correction with a smoothstep over two servo response
times (80 ms). During that interval the normal stance velocity came
back through the existing stance ramp and the height difference
faded into the normal height target. The resulting point was stored
in the stance latch, so the end of the ramp did not restore the
original step. The nominal placement for the next swing stayed
available to its planner.

| Scoped variant | Result |
| --- | --- |
| Issued seed with no correction toward the observed landing | Zero entry joint step. Later speed stop. |
| Issued seed and 80 ms landing correction | Zero entry joint step. Loaded foot travel over 180 ms fell from 7.76 to 6.75 mm, with normal impulse rising from 0.61 to 0.79 N·s. Peak local planar speed fell from 0.113 to 0.087 m/s. Route cleared 272/272 swings. Lowest command-aligned progress was 82.9% versus 83.5%. |
| Issued seed and 120 ms landing correction | Zero entry joint step. Later speed stop. |
| Fade from issued seed to the existing stance path over 40 ms | Route cleared 272/272, but loaded foot travel grew to 8.67 mm. The 20 and 80 ms fades stopped later. |

Applying the full transfer wherever the existing WAVE landing
anchor was selected led to a later stop in −55 ms. A horizontal-only
transfer passed the first three routes but made a smooth 3.1 mm
touchdown jump 41.1 mm in −75 ms. Even with a guard against increasing
the emitted jump, the original full transfer introduced one miss in
−45 ms and six in −65 ms. Those versions stayed in the trial binaries.

The guarded candidate first requires an observed flight and landing
admitted by the existing WAVE anchor. It looks for a stance command
moving away from the landing in world XY and with no more than 10 mm
of vertical change. It then requires at least a halving of the
resolved Cartesian target jump, the previous swing target to be
within one bus interval of the last issued joints, and the measured
landing to fit the 80 ms ramp using a directional joint travel
estimate and the 1.5× smoothstep peak slope. That version passed
20 of 21 routes. In −50 ms it applied during a 28 mm command jump
and caused a different foot to miss a later lift. The ordinary
resolved stance target would have taken 67.9 ms of joint travel
at that entry, versus 86.5 ms at the successful −55 ms transfer.
Only admit the transfer when the existing stance target exceeds
the same 80 ms window. The alternate landing needed 44.6 ms in
the −55 ms case before applying the profile factor. Both cases
passed the paired retest. These simulation-specific bounds are
part of a separate opt-in from the qualified release clock.

The foothold trace now records the previous issued angles and their
FK foot position. The boundary analyzer pairs the next contiguous
sample to recover the actual issued joint step. Its trace-only
build reproduced the −55 ms physics digest exactly.

The final server passed all 21 routes and all 5,527 scored swings.
There were zero held or unsupported states across 244,400 samples
and peak penetration was 2.07 mm. Only the −55 ms physics digest
changed. Its new digest matched the original scoped 80 ms trial
exactly. The same-binary comparison with the transfer disabled
reproduced its prior digest. Five focused CTests passed. The new
transfer stays off by default and can be selected with
`--shared-landing` in the replay runner.

Artifacts are in `D:/hexapod-wsl-recovery/handoff-20261114/stance-continuity-20261116`.

### Directional reach and useful stride (2026-11-16)

The reverse WAVE traces show that some feet start stance at the
directional reach boundary. For example, legs 0 and 1 entered
multiple stances with zero available travel along their emitted
motion direction at the commanded height. Middle-left entered the
selected −55 ms stance with about 2 mm and was within 1 mm of the
boundary in every loaded sample with a valid query. These are
geometric limits of the targets.

At 34.555 s in that route, a scoped experiment moved the middle-left
swing endpoint and its first stance target together toward the hip.
Timing and the command profile were held fixed. Chassis advance is
the planar displacement over the same 1.1 s window, and slip is
collision-sphere planar travel during the leg's own stance samples
carrying over 1 N. WAVE progress covers the whole command segment.

| Trial | Reach at stance entry | Chassis advance | Loaded slip | WAVE progress |
| --- | ---: | ---: | ---: | ---: |
| Reference | 2.1 mm | 50.0 mm | 9.33 mm | 82.9% |
| 6 mm swing and stance shift | 26.5 mm | 52.4 mm | 8.82 mm | 86.0% |
| 12 mm swing and stance shift | 39.8 mm | 53.2 mm | 10.64 mm | 82.7% |
| 18 mm swing and stance shift | 53.3 mm | 54.0 mm | 10.45 mm | 87.0% |
| 12 mm stance shift only | 39.6 mm | 52.6 mm | 9.21 mm | 86.7% |

All four scoped variants passed that route. In matched scopes on
nominal and −75 ms, the 6 mm paired shift added about 23 and 26 mm
of entry reach but increased loaded slip from 11.78 to 13.72 mm and
10.66 to 11.94 mm, respectively. Each route gained two later
clearance misses. A route-independent trial applied one 6 mm shift
during WAVE when it improved directional entry reach, fit the
nominal joint travel screen, and preserved the forecast support
intervals across the next two exchanges within one control tick.
It preserved nominal, raised −55 ms WAVE progress from 82.9% to
84.3%, and added one later −75 ms clearance miss. Keep step
placement at its original setting. No placement trial was retained
in the runtime.

The diagnostic now computes directional travel by intersecting the
motion ray with the fixed-height annulus. The former 1 mm scan
could step across a 0.2 mm unreachable interval. It also reports
separate sampled reach horizons for the resolved stance command and
the latest observed contact point, each capped at the next release.
On middle-left, the forecast put the command outside its planning
inset before release while the measured point remained inside in
62 of 251 compared previews across nominal and −55 ms.

The observed point forecast also needs qualification before it can
gate demand. At predicted release times at least 25 ms ahead, there
were 397 leg-preview records across the two runs where it forecast
an inset shortfall more than one tick early and the physics foot
still carried at least 1 N on average in a 20 ms window. Previews of
the same exchange overlap. This is a forecast comparison and does
not count independent lift events. Either horizon can be an input
to a foothold score, subject to validation against measured stance
load and motion.

Both read-only replay traces had the same physics digests as the
previous qualification. Foot reach, exchange preview and walk entry
CTests passed. Trials, comparisons and exact replay logs are in
`D:/hexapod-wsl-recovery/handoff-20261114/stride-reach-20261116`.

### Reach at the measured release (2026-11-16)

Use the actual body pose from the later control sample, while keeping
the selected world foot anchor fixed. Replay the path at 5 ms with the
original body forecast, then substitute measured translation and attitude,
allow for the recorded height-reference change, and compare the geometric
annulus with and without its 4 mm planning inset. The audit also checks the
moving measured foot and uses the physics sphere and normal impulse for
foot displacement and load. Match one prior forecast per first effective
swing command, using the outgoing leg and a bounded timing error. Results
from repeated predictions at scheduled times are recorded separately.

The audit of nominal and the −55 and −75 ms timing offsets matched 105
of 111 WAVE releases, and reconstructed all 4,824 recorded reach horizons.
Endpoint margins agreed within 1.4e−16 m. Among 324 supporting-leg
comparisons with sustained stance kinematics and at least 1 N average
normal load around the release, the observed-anchor forecast put 115
outside the planning inset somewhere on the path.

| What restored the fixed point to usable reach | Comparisons |
| --- | ---: |
| Substituting the measured body pose while keeping the inset | 1 |
| Using the physical annulus at the measured pose | 104 |
| Fixed anchor still outside the physical annulus | 10 |

The last ten cases were all L3. The extrapolated fixed point exceeded
the physical annulus by 0.14–1.59 mm on the measured-body path. The
moving measured foot remained inside, and the collision sphere moved
a median 0.66 mm horizontally between prediction and release. The
inset still serves as reserve for the next motion. Spending it rarely
described a leg losing its ability to carry the current load in this
replay.

An offline 6 mm inward shift put all ten fixed points inside the
physical annulus, with a smaller loaded-contact hull margin in five
cases at release. A search for the smallest offset on a bounded
horizontal grid found 0.5–2.5 mm candidates for all ten that kept
the physical reach and the observed loaded-foot hull margin across
the sampled interval. This comparison holds the body path, load
membership and other feet at their recorded values. A physics run
is needed to measure the altered foot's arrival, load and stride.

The controller now emits the full-precision pose and world reference
points under the existing exchange trace switch. All three replays
pass and reproduce their prior physics digests. Three focused CTests
pass. To replay the audit from the repository root with a rebuilt
server and simulator:

```bash
python3 scripts/qualify_gait_handoffs.py --shared-landing --keep-traces \
  --case nominal --case ripple-wave-55-early --case ripple-wave-75-early \
  --output /tmp/hexapod-reach-audit
python3 scripts/analyze_wave_reach.py --rows /tmp/hexapod-reach-audit/nominal \
  /tmp/hexapod-reach-audit/ripple-wave-55-early /tmp/hexapod-reach-audit/ripple-wave-75-early
```

Per-release comparisons and the offline placement search are saved in
`D:/hexapod-wsl-recovery/handoff-20261114/reach-decomposition-20261116`.

### L3 placement through swing and stance (2026-11-16)

The scoped live test takes the 2.5 mm horizontal candidate for the
−75 ms route at the L3 landing at 36.990 s. Its world shift is
(−2.466, −0.413) mm. The same binary with the experiment disabled
reproduced the prior physics digest and cleared 273/273 swings.
All trials used the existing simulation release clock and shared
landing settings. Cadence and the support and clearance gates were
held fixed.

First, freeze the existing swing landing point late in flight, either
with or without the 2.5 mm correction, and carry that world XY to
first observed stance. The resulting reference changed the terminal
swing path, but the desired XY became unreachable at normal stance
height. The clamp accepted zero XY change during stance in both
trials. The unshifted frozen point was 1.9–2.4 mm outside the physical
annulus over the first three stance samples of the matched baseline.
The offset brought it closer, with 0.6–1.1 mm still outside. Keeping
the shifted point would require raising the commanded body-frame
foot Z by 5.25–6.0 mm to recover the 4 mm planning inset. These are
geometric calculations on the recorded poses. The unshifted carry
missed one later swing. The shifted carry reached the planar speed
limit at 39.275 s.

The next trial applied the same world XY delta to the terminal swing
reference and the first stance reference before projection, and let
the planned stance latch carry it forward. The terminal correction
ramped in from 55% swing phase. The recorded stance seed changed by
2.5 mm before projection. At the 37.490 s release, the emitted target
had moved 0.43 mm along the proposed direction compared with baseline.
The real collision sphere had moved 0.10 mm in the opposite direction.
In the last 100 ms of baseline swing the tibia was at the 0.020 rad
command step on 19 of 20 ticks. At the last swing tick, the emitted
foot target was 27.7 mm from the FK point of the previous issued joints. Both the reachable
target projection and joint delivery matter at the boundary.

| Placement trial | Fixed-point reach in the last 45 ms before release | Body advance to release | Loaded L3 travel to release | Full route |
| --- | ---: | ---: | ---: | --- |
| −75 ms reference | −1.59 mm | 35.51 mm | 8.06 mm | 273/273 |
| −75 ms 2.5 mm relative shift | −1.57 mm | 35.37 mm | 7.69 mm | 270/272, two misses |
| −75 ms 1.25 mm relative shift | −1.73 mm | 35.79 mm | 6.73 mm | Speed stop at 39.290 s |
| −75 ms 2.5 mm shift from 20% phase | −1.57 mm | 35.27 mm | 8.41 mm | Speed stop at 38.055 s |
| −55 ms reference | −0.23 mm | 28.04 mm | 9.64 mm | 272/272 |
| −55 ms 0.5 mm alternate landing | −0.40 mm | 27.35 mm | 9.16 mm | 272/272 |

Advance is projected onto the matched reference body's displacement
direction. Loaded travel sums the ground-parallel physical sphere
motion on samples over 1 N. The −55 ms alternate increased collection
over the full WAVE segment from 82.9% to 85.7%, while local advance to
the first release fell and the fixed-point margin decreased. The
−75 ms trials reached the target release, including the earlier shift
that stopped later in WAVE. No variant established that the proposed
foothold offset buys more repeatable stride. The placement changes
stay in the trial binaries.

The named bottleneck is now the swing endpoint delivery and its
compatibility with stance height. Plan a common reachable point for both
phases while there is enough joint travel left to reach it. Check the
last issued swing point and measured contact before accepting its
stance reference. A small geometric correction late in the path
can disappear inside a much larger lift and stance tracking error.

Trial source, command logs and matched results are in `D:/hexapod-wsl-recovery/handoff-20261114/l3-foothold-20261116`.

### Joint-rate fit for the shared L3 endpoint (2026-11-16)

A test-local plan fits lift and arrival from the last issued joints on
the same −75 ms release at 36.735 s. The measured window from
effective swing start to scheduled stance at 36.990 s is 255 ms.
Trials leave cadence, support authority and release gates fixed.
Descent targets either the estimated ground plane or the normal
stance depth. Both can use the same world XY in first stance while
preserving its ordinary Z request.

The initial 18 mm and 12 mm lift plans did not fit the available
issued-joint travel. Searching the lift point and height found
feasible issued paths. Their behavior through the next release was:

| Test-local path | Issued arrival after swing start | Command XY step at stance | Peak physical clearance in scored swing window | Body advance to next release | Cleared/scored |
| --- | ---: | ---: | ---: | ---: | ---: |
| Matched reference | — | 31.66 mm | 5.62 mm | 35.51 mm | 273/273 |
| Ground endpoint, 245 ms slot | 240 ms | 4.37 mm | 0.07 mm | 30.97 mm | 191/193, stopped later |
| Ground endpoint, 220 ms slot | 215 ms | 3.96 mm | 0.08 mm | 30.31 mm | 271/272 |
| Stance-depth endpoint, 245 ms slot | 240 ms | 4.50 mm | 0.36 mm | 31.07 mm | 269/274 |
| Ground endpoint, 245 ms slot, no stance carry | 240 ms | 3.83 mm | 0.07 mm | 31.03 mm | 271/273 |

The issued joints reached the fitted goals before scheduled stance.
The measured foot was still 44–56 mm horizontally from the planned
anchor at entry. The 245 ms ground fit reached the anchor exactly
in the first emitted stance target. Removing the explicit stance
carry left the same clearance miss. The main regression occurred
before stance ownership could matter.

A second test preserved the reference lift and attempted only a
terminal move as soon as measured contact was false and swing phase
passed 0.44. At that tick 140 ms remained. The rate-limited profiles
needed 317 ms to get to the normal stance XY at ground height and
182 ms at stance depth, including the profile and sample allowance.
Both fits were rejected. The physics SHA-256 matched the 273/273
reference on both runs. In that reference the fused contact had
already opened when the physical toe was only about 0.08 mm clear.
The physical toe first exceeded 1 mm clearance with only 115 ms
until stance.

The reference unload timeline shows where the travel went. At
100 ms after swing start, the emitted lift was 43.0 mm and previous
issued FK was 20.5 mm above estimated support height, while the
physical toe was still at the plane. At 150 ms the reference had
36.6 mm of issued clearance and 2.02 mm of physical clearance.
At the same instant, the 245 ms ground fit had already dropped
to 9.4 mm of issued clearance and the toe was 0.07 mm clear
with contact impulse again present. The planner turned the joints
toward landing while the plant was still unloading. Those rows are
in the saved per-tick unload timelines.

A third test waited for at least 1 mm of controller-estimated
clearance and searched closer endpoints at standard stance height.
It projected the measured toe and issued toe toward the reachable
stance annulus, then searched between those points and the ordinary
stance target. At the first eligible sample, estimated clearance was
1.20 mm and 120 ms remained. The shortest paths in that search
needed 321 ms at ground height and 201 ms at stance depth. Neither
search found a valid fit. Both runs reproduced the reference physics
digest and 273/273 clearance result. This search only covers the
named L3 exchange and its sampled horizontal endpoints.

The comparison traces, test-local C++ and JSON scorecards are in
`D:/hexapod-wsl-recovery/handoff-20261114/l3-shared-endpoint-20261116`.
No production gait logic was changed by these trials.

### Relieve L3 stance preload before the scheduled swing (2026-11-16)

At the last stance tick in the −75 ms reference, the emitted
target and issued FK were both 17.4 mm below the remembered support
height. The physical toe was on the plane. Matching the simulator
motor substeps to this release found no saturation on L3 from 80 ms
before release through scheduled stance. During the first 140 ms,
peak applied torque was 7.8% of the available envelope and absolute
femur tracking error reached 0.295 rad. The torque trace reproduced
the reference physics digest. The command is still unwinding a
loaded stance posture as swing starts, even though stall torque
is available.

The first intervention ramped away part of the vertical stance
preload during the authorized approach to release. It kept the
nominal horizontal target, live support authorization, joint-rate
limits and gait schedule. The second intervention applied an early
swing height floor with the same horizontal target. First clearance
requires two consecutive physics samples above 1 mm. Touchdown
requires two loaded samples (at least 0.5 N) after clearance. Both
times are relative to the same effective swing start. Advance is
projected along the reference body's displacement to the next
release, starting from each run's own scheduled stance entry.

| Scope on L3 | First clearance | Scored peak | Physical touchdown | Advance to next release | Loaded slip | Route |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| Matched reference | 140 ms | 5.62 mm | 255 ms | 35.78 mm | 8.06 mm | 273/273 |
| 55 ms relief to 3 mm depth | 95 ms | 12.54 mm | 270 ms | 35.81 mm | 6.89 mm | 192/192 before speed stop |
| 55 ms relief to 8 mm depth | 90 ms | 13.20 mm | 270 ms | 35.20 mm | 6.18 mm | 192/193 before speed stop |
| 80 ms relief to 3 mm depth | 125 ms | 6.36 mm | 250 ms | 36.11 mm | 7.72 mm | 192/195 before speed stop |
| Early swing height floor | 130 ms | 6.63 mm | 255 ms | 36.10 mm | 8.39 mm | 270/273 |
| 55 ms relief to 3 mm, 8 mm earlier descent correction | 95 ms | 12.47 mm | 260 ms | 34.64 mm | 7.11 mm | 195/195 before speed stop |
| 55 ms relief to 3 mm, 14 mm earlier descent correction | 95 ms | 12.47 mm | 265 ms | 34.37 mm | 9.03 mm | 192/193 before speed stop |
| 40 ms relief to 10 mm depth | 95 ms | 11.90 mm | 270 ms | 34.44 mm | 7.12 mm | 272/272 |
| 35 ms relief to 13 mm depth | 120 ms | 7.38 mm | 260 ms | 35.70 mm | 9.46 mm | 193/193 before speed stop |

The 40 ms trial more than doubled the local clearance and finished
the full route. It had one fewer scored L3 swing and WAVE command
collection fell from 82.2% to 80.7%. Local travel also fell by
1.34 mm. This is evidence about useful lift, without a stride
improvement. None of these trials had a held or unsupported sample.

Advancing touchdown after verified lift brought load transfer back
within 5 ms of the reference, and the route still stopped later.
In the 55 ms relief-only trial the last 100 ms before the speed
stop included 0.395 N·s of rear-left friction impulse along the
measured velocity change. The same leg supplied 0.004 N·s in the
matched reference window. The 80 ms trial had its largest forward
impulse on middle-left. The stops have different late support
distributions. A replay holding WAVE in place of the subsequent
TRIPOD command pushed the 55 ms trial's stop from 39.265 to
49.920 s, but introduced additional clearance misses. The matched
WAVE-hold reference also failed the extended gait. Changing the
transition shows the immediate speed stop is conditional on what
follows the lift, with other problems in sustained WAVE.

A separate state-triggered screen removed the leg and timestamp
selectors. It required observed contact, live authorization with
60 mm of support margin, a reach-limited stance command and at
least 15 mm of both issued and emitted depth. It ramped toward
10 mm depth in the last nominal servo response time before
release. Nominal passed (272/272). The −55 ms route gained a
clearance miss (270/271), and −65 and −75 ms stopped after the
later transition. The −75 ms run first applied relief to other
legs and never applied it to the selected L3 exchange. A read-only
census of the reference found six candidate stance windows before
the later transition. Their mean loads over the preceding 25 ms
ranged from 0.29 to 1.23 N. L3 carried 0.33 N. A lower-load filter
would still include an earlier rear-right release. The next useful
discriminator is how the other feet take up the unloading foot's
weight and what reserve remains at the next exchange. The
state-triggered relief stayed in the trial binary.

The traces, binaries and per-tick scores are in
`D:/hexapod-wsl-recovery/handoff-20261114/l3-unload-20261116`.
The timing, relief depths and descent offsets above are scoped replay
settings.

### Trace the receiving supports through the next gait handoff (2026-11-16)

Matched physics traces compare the reference, the 40 ms L3 relief
that completed the route, and the 55 ms relief that stopped.
In L3's first 100 ms of swing, the reference averaged 0.18 N on L3.
Both relief variants reduced that to 0.07–0.08 N. The largest
loads in all three were on R3, R2 and L1. Over the last 60 ms
before the next release, R2 and L1 carried about 6.2 N each,
with about 1 N on L3. In the 150 ms following that release,
L2 joined the principal supports and averaged 3.1–3.6 N.
The normal load comparison through these two exchanges does
not distinguish the stronger relief that stops later.

The earlier forecast excludes the departing foot and gives
roughly 106 mm of continuing margin at the L3 release. At the
R3 release 755 ms later, it reports a margin within 1.4 mm of
zero in all three runs. R2 and L1 still carry substantial load.
These are separate observations. A geometric preview of the
first exchanges does not describe the later transition or the
direction of the horizontal impulse.

The divergence at the WAVE-to-TRIPOD request is much larger.
Over the first 100 ms, the reference and moderate relief had
negligible mean L1 load, and L2 carried 6.00 and 6.35 N.
The strong relief kept L1 on the ground in a planned swing.
It averaged 6.04 N, while L2 averaged only 1.25 N. L1 was
authorized to lift at the gait switch and commanded up to
54 mm above its remembered plane, yet stayed near the plane
well into descent. In the 100 ms before the speed stop it
supplied 0.395 N·s of friction impulse along the velocity
change, versus 0.004 N·s for L1 in the matched reference.
This is a failed unload with a direction-changing stance
impulse during the planned swing.

The first paired trials kept the same 55 ms L3 relief. They
changed only the affected transfer using observed contact and
the existing liftoff gate. Reducing L1's horizontal target
error by up to 20 or 40 mm with its vertical target preserved
left it loaded. Increasing L2 stance depth by up to 5 mm
redistributed part of the load from L1 to L2 but still stopped
on speed, alone and with the 20 mm change. A 30 mm minimum
vertical target on the still-loaded L1 acted late, once the
ordinary target dropped below the floor. That completed all
12,000 samples but still missed the original L1 swing. Its
first confirmed 2 mm clearance after the gait change was at
215 ms. Preserving the horizontal target and increasing
vertical clearance changed the late impulse, with too little
time to recover the scored middle of swing.

Raising the post-handoff clearance floor from 30 to 40 mm
advanced confirmed L1 clearance from 215 to 205 ms. The 40 and
50 mm settings produced identical physics, both at 271/272.
The first change in the issued joints appeared 135 ms after
the switch for the 35–50 mm floors. Across the preceding 27
joint steps, the baseline reached the 0.020 rad cap 27 times
on coxa and tibia and 26 on femur. The 40 mm horizontal
correction also took 135 ms to change the issued path.

A lift floor applied at the first authorized L1 swing tick in
WAVE changed the issued path before the handoff. It reduced
L1's first-100-ms mean load from 6.04 to 4.58 N, yet still
stopped on speed. Keeping the late floor as well completed
the route with the same one L1 miss. A joint-space priority
trial at the same early release selected from in-bounds
directional slew steps and penalized planar deviation. The
direct FK version and an unloaded 40 ms servo-response
version both stopped at the same physics sample. Pairing the
response version with late lift completed at 271/272. The
local joint response estimate excludes external contact
forces and does not predict actual unloading.

All trial physics samples were healthy or recovered. The
late lift separates overspeed from clearance: it can stop
L1 driving the final acceleration while the scored middle
of its swing still fails. Neither the larger Cartesian
targets nor the brief joint-priority path qualified a
stronger L3 relief policy. The original controller is
unchanged.

The normal and friction impulse comparisons, forecast pairs, trial
source and route scores are in
`D:/hexapod-wsl-recovery/handoff-20261114/l3-load-reserve-20261116`.

### Keep or restart the grounded L1 swing at the gait switch (2026-11-16)

All trials used the strong 55 ms L3 stance relief on the same
−75 ms replay. The experiment selected L1 at the 39.000 s
WAVE-to-TRIPOD request because its previous phase was swing and
contact was still observed. The switch stayed in the normal
scheduler and controller when the experiment was inactive.
The control with the experiment off reproduced the preceding
55 ms relief trace exactly, including the stop at 39.265 s.
Every active variant matched it through the gait request.

First keep the outgoing WAVE gait until two controller samples
confirm clearance of at least 2 mm without contact, or until two
contact samples follow that confirmed flight. Both used a 280 ms
wait budget. Retaining WAVE with the incoming motion demand
reached neither condition within that window. The two triggers
produced identical traces and stopped at 39.370 s. Retaining the
previous WAVE motion demand as well still reached neither
condition and stopped at 39.450 s.

The alternate branch lets the other feet proceed into TRIPOD,
sets L1 to deliberate stance and consults the normal exclusion
gate before reserving a new swing. The ordinary slot uses
elapsed phase through the normal foot planner. The fitted slot
uses a joint-rate bounded lift and descent through a forecast
ground point. Its feasibility check compares travel from the
previous issued and measured joints. It cannot establish whether
the plant will unload. The inherited 60 ms attempt is still
counted as a clearance miss. The replacement is scored as its
own swing. Neither branch changes support or clearance limits.

| L1 treatment | Replacement L1 scored clearance | Scored route |
| --- | ---: | --- |
| Strong relief control | — | 192/192 before speed stop |
| Continue WAVE to clearance or touchdown | — | 193/195 before speed stop |
| Continue WAVE and its previous command | — | 193/194 before speed stop |
| Remain support until natural stance, no replacement | — | 192/193 before speed stop |
| Hold 40 ms, ordinary 220 ms slot | No clearance | 192/194 before speed stop |
| Hold 60 ms, ordinary 245 ms slot | 7.55 mm | 271/273, complete |
| Hold 100 ms, ordinary 245 ms slot | 15.24 mm | 271/273, complete |
| Hold 60 ms, ordinary 285 ms slot | 19.17 mm | 272/274, complete |
| Hold 60 ms, fitted 245 ms slot | No clearance | 192/194 before speed stop |
| Hold 60 ms, fitted 320 ms slot | No clearance | 271/273, complete |
| Hold 60 ms, fitted 390 ms slot | 4.79 mm | 271/273, complete |

Confirmed physical flight uses two successive physics samples
more than 2 mm clear. Confirmed landing uses two successive
samples carrying at least 0.5 N after flight. The 60 ms hold
with the 245 ms slot first met physical clearance at 39.220 s
and landed at 39.430 s, 125 ms after its replacement slot
ended. L1 rejoined the scheduled stance after confirmed
flight and observed contact at 39.500 s. The 100 ms hold
and the fitted 390 ms
slot rejoined nominal stance before filtered contact returned.
The ordinary 285 ms slot completed with physical landing at
39.475 s and observed contact by its rejoin at 39.505 s.

The strongest ordinary replacement collected 98.9% of the
following TRIPOD command and peak route speed was 0.236 m/s.
The 60 ms hold with the 245 ms slot collected 97.9% and
limited the first 270 ms of the handoff to 0.141 m/s, versus
0.260 m/s in the strong-relief control that stopped. All
variants had zero held or unsupported physics samples.

Through the following two exchanges, the repeatable failure
is R1. With the 245 ms ordinary slot and 60 ms hold, R3 and
L2 reach 16.36 and 27.42 mm of clearance at their first
TRIPOD release. R1 is scheduled to lift with them, still
averages 4.25 N over the middle half of the elapsed swing
and peaks at just 0.023 mm of scored clearance. L1 carried
2.50 N over that same interval. The next group (L3, R2,
L1) all clears. The 100 ms hold, 285 ms ordinary slot and
390 ms fitted slot repeat this pattern. Confirming L1's
return alone does not establish that the next three feet
can all unload. None of the variants passed the unchanged
clearance gates, and all policy changes stayed test-local.

The source, physics traces, load census and scorecards are in
`D:/hexapod-wsl-recovery/handoff-20261114/l1-handoff-ownership-20261116`.

### Stagger the first TRIPOD release after L1 lands (2026-11-17)

The control repeats the −75 ms replay with the 55 ms L3 relief
and the test-local 60 ms planted hold and 285 ms L1 replacement
slot. Its physics digest matches the previous 272/274 result.
At R1's scheduled release (39.505 s), R1 still carried 4.22 N
and its issued FK was 4.82 mm below measured FK in body Z.
The exclusion margin was +87 mm and the gate authorized
lifting through the first 100 ms. R1 peaked at only 0.008 mm
of physical clearance in the scored window. The ordinary
reference without the earlier L3/L1 interventions had 2.25 N
on R1 at its scheduled release and achieved 8.51 mm of
clearance. Its measured-to-issued body Z gap at release was
similar. The gap alone does not identify the failed exchange.

The scoped extension kept R1's ordinary phase and held one
or both of the other scheduled legs in observed stance. It
recorded a new release for each held leg through the existing
support gate, then rescaled its remaining natural swing phase.
No motion demand, rate limit, or clearance gate was changed.
If contact was lost during the wait, the trial released its
phase override for that leg. The 120 ms trial allowed the wait
to end early on confirmed R1 clearance. Its timing limit
expired first.

| Stagger on first TRIPOD release | R1 scored clearance | All other swings after the inherited L1 miss clear | TRIPOD collection | Full route |
| --- | ---: | --- | ---: | --- |
| Control | 0.008 mm | No | 98.9% | 272/274 |
| R3 and L2, 40 ms | 0.003 mm | No | 97.4% | 271/273 |
| R3 and L2, 80 ms | 2.49 mm | Yes | 96.9% | 272/273 |
| R3 and L2, 120 ms or R1 flight | 6.41 mm | Yes | 97.1% | 272/273 |
| R3 only, 80 ms | 0.032 mm | No | 97.5% | 271/273 |
| L2 only, 60 ms | −0.017 mm | No | 97.1% | 271/273 |
| L2 only, 80 ms | 5.54 mm | Yes | 97.8% | 272/273 |
| L2 only, 100 ms | 6.29 mm | Yes | 98.1% | 273/274 |

In the 80 ms L2-only run, R1 first exceeded 2 mm for two
consecutive samples at 39.860 s and first carried two samples
of at least 0.5 N after that flight at 39.980 s. R3 and L2
cleared 16.67 and 24.25 mm. The next group also cleared, with
14.65–19.04 mm of scored clearance. The 100 ms L2-only
trial reaches 2 mm at 39.850 s and retains the same full-route
swing count as the control.

L2 was carrying an average 1.04 N during the opening 80 ms,
versus 0.54 N in the control. Its impulse along simulator X
went from −74.6 to −155.3 mN·s in that interval. There is no
immediate unloading of R1: over 39.590–39.700 s it carried
7.38 N in the stagger and 6.60 N in the control. Over
39.860–40.000 s it dropped to 0.25 N in the stagger versus
3.28 N in the control, while R2 and L1 carried more of the
load. The useful effect crosses several contact events. Merely
adding another nominal support or maximizing the initial margin
does not predict it. R3-only delay is the matched negative
comparison.

An 80 ms L2 hold also recovered R1 with the earlier 245 ms
L1 replacement slot, yielding 6.36 mm and 272/273. When the
preceding L1 hold was lengthened to 100 ms, the stagger
did not arm. The new R1 phase arrived before observed
L1 return, so that condition was respected.

Moving the WAVE-to-TRIPOD request by one control tick in
either direction made the 80 ms and 100 ms L2-only delays
miss R1. At −5 ms, L2 was returned to its ordinary phase
after roughly 30 ms because the contact observation went
false. Its physical sphere remained at the plane and
carried about 1 N at the first sampled false observation.
At +5 ms, L2 completed the prescribed hold and R1 still
missed.

The next trial retained only the held foot's command for
up to 20 ms of missing contact when simulated joint state
remained valid and measured FK height stayed within 1 mm
of its held reference. Release still needed observed
contact and the usual lift authorization. That recovered
R1 at −5 ms to 4.60 and 7.81 mm with 80 and 100 ms delays.
The 100 ms result on the original timing was byte-for-byte
identical. At +5 ms the dropout tolerance had no effect
and R1 still achieved only 0.014 mm with 100 ms delay.

With the same contact check and a 120 ms L2 hold, R1
cleared at all three adjacent timings:

| WAVE-to-TRIPOD request offset | R1 scored clearance | Physical R1 flight begins | TRIPOD collection | Route |
| --- | ---: | ---: | ---: | --- |
| −5 ms | 8.41 mm | 39.850 s | 97.4% | 272/273 |
| 0 ms | 8.13 mm | 39.830 s | 97.6% | 272/273 |
| +5 ms | 5.02 mm | 39.855 s | 97.2% | 272/273 |

At +5 ms a 140 ms hold also cleared R1 at 6.27 mm. In all
four runs the original failed L1 attempt was the only
remaining clearance miss. Each completed all 12,000 samples
with zero held or unsupported samples. The original
timing's following group cleared as before.

At ±10 ms the same 120 ms hold and dropout tolerance
also recovered R1. The matched −10 ms control scored
0.007 mm, and the trial scored 7.73 mm with 96.8% TRIPOD
collection. The +10 ms control scored 0.023 mm, and the
trial scored 3.04 mm with 97.5% collection. The full routes
scored 272/273 and 273/274, respectively. The five timing
comparisons use the same prior L3/L1 interventions and
the same L2 hold policy. They establish repeatability
within this local timing bracket. Every run still scores
the inherited L1 attempt as a miss.

Sources, traces and machine-readable comparisons are in
`D:/hexapod-wsl-recovery/handoff-20261114/r1-tripod-stagger-20261117`.
No runtime policy was retained.

### Unload L1 before the final WAVE release (2026-11-17)

The scoped control retained the 55 ms L3 relief, the 60 ms
planted hold and 285 ms replacement for a grounded L1 at
the gait switch, and the 120 ms L2 stagger with contact
dropout tolerance. It reproduced the previous control's
physics digest and its single missed L1 attempt.

The issued L1 FK started only 0.37 mm below measured FK in
body Z. The foot still carried 3.03 N when WAVE released it
at 38.940 s. R1 carried little load and lost its observed
contact around 38.950 s. R3 still had a 5.5 mm physical
gap at that time. When R1 was no longer available, the L1
exclusion margin dropped from roughly +86 mm to −13 mm.
L1 was returned to stance 35 ms after its release. R3
regained physical contact near 38.990 s, just before the
requested TRIPOD switch.

Continuous elapsed slots preserved the original L1 swing
across the switch and paused the clock during grounded
support holds. They let the normal foot planner shape the
commands and kept the existing grounded lift authorization.

| Original L1 trajectory | Scored clearance | Route |
| --- | ---: | --- |
| Matched control | −0.24 mm | 272/273 |
| Continue for 245 ms | −0.09 mm | 192/193 before speed stop |
| Continue for 285 ms | −0.19 mm | 192/193 before speed stop |
| Continue for 345 ms | 1.81 mm | 193/193 before speed stop |
| Continue for 285 ms, wait at lift phase for observed flight | 11.38 mm | 271/273, later L1 and R1 misses |
| Ease L1 preload for 65 ms before the release | 20.37 mm | 271/272, later R1 miss |
| Same easing plus 285 ms continuation | 0.03 mm | 192/193 before speed stop |
| Retain R1 to a 3 mm support depth during the opening transfer | −0.34 mm | 271/273, L1 and R1 miss |
| Retain R1 to a 6 mm support depth | 18.91 mm | 271/272, later R1 miss |

The 65 ms relief applies a 30 ms ramp while L1 is still
planned, authorized and observed in stance. It eases the
normal vertical target toward the last observed support
height, with the usual reach projection. At release,
normal load fell from 3.03 to 1.64 N and the subsequent
L1 exclusion margin stayed above +86 mm. On the original
swing, two successive physics samples exceeded 2 mm at
39.045 s, the scored peak was 20.37 mm, and two successive
samples carried at least 0.5 N after flight at 39.265 s.
The existing gait transition continued the same swing and
the grounded replacement never armed. Physical flight
was confirmed after the request without an intervening
planned stance or a new swing. Commanding deeper R1
stance could independently remove the early hold, which
shows that how load is shared matters as well as the
duration of L1's swing slot.

### Carry the original L1 touchdown into the TRIPOD exchange

An added observer also made the original
L1 swing eligible for the later stagger after two consecutive
clear samples and two later contact observations. The event
selector reached the R1 release, but observed contact on L2
was false at that tick. L2 had started losing contact
observations roughly 10 ms earlier, while its measured
sphere stayed within 0.04 mm of the plane and it intermittently
carried about 1 N.

Preserving L2's planned hold when valid simulated FK stayed
within 1 mm of recent observed ground and contact was absent
for at most 20 ms allowed enrollment. The ordinary gate
still authorized release. At the original request timing,
the 80, 120, 150 and 180 ms settings all gave the same
result because the gate never cleared the held release
before its permitted phase window. L1 and L2 did not support
the chassis as intended. L1 re-lifted while scheduled in
stance and L2 was lightly loaded. R1 averaged approximately
6 N late in this overlap and missed its scored clearance.

A separate scoped trial commanded L1 3 or 6 mm below its
observed touchdown height in the opening TRIPOD stance. A
paired variant also added an L2 support floor. The L1 floor
increased its first-40-ms load from 2.85 N to 3.69–3.85 N.
In the following 40–120 ms L1 carried only 0.33–0.37 N.
All versions completed, with R1 still the only clearance
miss. Sustaining load on the receiver depends on the
evolving stance geometry and commands.

The same 65 ms relief and L2 admission grace recovered the
original L1 swing at all five tested gait-request timings:

| WAVE-to-TRIPOD request offset | Original L1 clearance | First TRIPOD R1 clearance | Full route |
| --- | ---: | ---: | --- |
| −10 ms | 17.46 mm | 0.007 mm | 271/272 |
| −5 ms | 20.97 mm | 4.50 mm | 271/271 |
| 0 ms | 20.37 mm | −0.003 mm | 269/270 |
| +5 ms | 17.64 mm | 0.018 mm | 271/272 |
| +10 ms | 14.09 mm | 0.039 mm | 272/273 |

At −5 ms the gate authorized L2's release about 200 ms
after the R1 release, despite the 120 ms minimum. R1
cleared, and the remaining TRIPOD group also cleared.
TRIPOD collection was 96.0%. At ±10 ms the stagger was
ineligible at enrollment. At 0 and +5 ms it enrolled
but did not authorize release in the permitted
phase window. The L1 result repeated across this bracket. The combined
handoff only passed at −5 ms. Holding both R3 and L2 in
the centered and −5 ms tests left R1 grounded. The 50, 60,
70 and 80 ms L1 relief leads also failed their respective
screens. The 65 ms timing is a local replay setting.

The −5 ms success repeated with an identical physics digest.
At the same timing, keeping L1 relief and disabling the
stagger also passed, with 272/272 swings, 4.04 mm of R1
clearance and 96.7% TRIPOD collection. The shifted request
therefore admits a successful receiving sequence with normal
TRIPOD scheduling. The centered route still needs a
different transfer. Changes stayed in the test binaries.

The local sources, physics traces and machine-readable scores
are saved in
`D:/hexapod-wsl-recovery/handoff-20261114/l1-wave-unload-20261117`.

### Recover the receiving support during R1's first TRIPOD swing (2026-11-17)

The reference keeps the tested 65 ms L1 preload relief and
ordinary TRIPOD scheduling, with no L2 stagger. The rebuilt
comparison binary reproduced the centered replay's digest.
The centered case missed R1. The preceding −5 ms case
cleared 272/272 swings.

| Physical event or controller value | Centered request | −5 ms request |
| --- | ---: | ---: |
| L1 exceeds 2 mm for two samples | 39.045 s | 39.050 s |
| L1 carries 0.5 N for two samples after flight | 39.265 s | 39.270 s |
| Planned R1 release | 39.515 s | 39.520 s |
| Initial R1 lift margin | +87.60 mm | +87.58 mm |
| Initial issued R1 FK minus measured FK, body Z | −2.31 mm | −2.44 mm |
| L1 renews 0.5 N support for 20 ms after contact interruption | 39.770 s | 39.745 s |
| R1 gate first stays open for 20 ms after its mid-swing interruption | 39.790 s | 39.750 s |
| R1 reaches 2 mm for two samples in swing | — | 39.910 s |

Initial L1 touchdown lead was 250 ms in both cases. L1
subsequently unloaded while scheduled to support, and R2
carried weak load in part of R1's middle phase. The
difference is the renewed support. During 200–280 ms
after R1's scheduled release, the R1 gate stayed open
for 5 ms centered and 50 ms in the passing replay.
R1's peak emitted world height relative to remembered
ground was 43.1 and 44.0 mm in those intervals. By that
point, the issued paths and physical load distribution
had diverged. R1 did not need a larger swing command
to distinguish the cases.

A scoped gait admission trial kept the incoming motion
demand and ran WAVE until observed L1 flight or touchdown.
The first condition switched after 50 ms and the second
rejoined the natural schedule after 110 ms, before
touchdown confirmation. Both runs stopped on speed.

The next trial paused the scheduled R1 swing at physical
contact when the live exclusion result closed. The short
versions used a cap and let the original scheduler resume
when it expired. The 80 and 200 ms caps cleared 272/272
and 273/273, while 140 ms stopped on speed. The passing
caps expired with the exclusion gate still closed.
They serve as timing counterfactuals. The strict version
keeps the grounded foot in stance and waits for the live
result to authorize continuation. It cancels the attempt
if the bounded hold expires while still unresolved.

The 200 and 240 ms strict holds expired and the original
R1 swing remained a miss. With a 320 ms budget, the
centered replay first resumed on authorization after
285 ms of hold and accumulated another 10 ms of hold
during a later interruption. R1 reached 14.42 mm,
TRIPOD collection was 99.7%, and the route cleared
273/273. R1's slot extended to 40.520 s while the next
group began at 40.050 s. That group all cleared, but
the overlap changes the planned support exchange.
Requiring simultaneous L1 and R2 contact throughout
the interruption also canceled the attempt in the 260
and 340 ms cases.

With the same 320 ms budget on the neighboring request
timings, the −5 ms run passed. The −10 and +5 ms runs
resumed on authorization, then canceled when support
failed again before confirmed clearance. The +10 ms
run ran out of hold time before authorization returned.
All three retained a scored R1 miss. This supports
waiting for live authorization and checking that the
receiving group can hold long enough for physical lift.

A separate trial captured the measured L1 world XY at
its touchdown after flight. It waited for scheduled stance
and nudged the normal horizontal target toward that point,
with a ramp and a 250 ms window at the centered timing.
It kept the ordinary requested height through the existing
reach projection. With 16 mm of maximum horizontal
adjustment the centered route cleared 272/272 swings.
R1 scored 5.12 mm and TRIPOD collection was 96.9%. The R1
gate was open for 35 ms in the 200–280 ms interval, versus
5 ms in the control. With 8 mm of adjustment the route
also cleared. A 24 mm adjustment, adding a vertical depth
request, adding another R2 anchor, or anchoring at the
earlier touchdown all missed the R1 swing. The original
16 mm anchor also missed at all four shifted request timings
in the ±10 ms bracket.

Combining the touchdown anchor and strict pause cleared
the centered run with 15.31 mm of R1 clearance and
272/272 swings. Total hold increased to 300 ms. The
three neighboring timings already failing the strict
pause all still canceled R1. Every physics sample
across these trials had healthy or recovered status.
The test-local controller changes were kept out of
production.

The matched physics windows, sources and machine-readable
comparisons are in
`D:/hexapod-wsl-recovery/handoff-20261114/l1-receiving-sequence-20261117`.

### Reserve support through R1's physical lift (2026-11-17)

The strict-pause reference was replayed with the 65 ms L1
relief. The same binary with reservation disabled reproduced
the centered trace. Flights below require two physical samples
above 2 mm. The forecast at resumption uses the remaining
natural stance phase and the current scheduled phase rate.

| TRIPOD request offset | Actual time from resumption to next planned release | R1 physical flight after resumption | Result before reservation |
| --- | ---: | ---: | --- |
| −10 ms | 140 ms | — | R1 loses authorization at the next release |
| −5 ms | 195 ms | 260 ms | Clears all swings |
| 0 ms | 175 ms | 260 ms | Clears all swings |
| +5 ms | 110 ms | — | R1 loses authorization at the next release |
| +10 ms | — | — | Time budget expires before resumption |

The phase forecasts were 138 ms centered, 115 ms at −10 ms
and 88 ms at +5 ms. They predicted an overlap with a
260 ms R1 lift in every case. The initial projected
support margin and the number of planned contacts cannot
establish how the next exchange will carry load. R2 had
zero directional stance travel at each sampled resumption
in the four cases that reached one. It carried little
weight through most of the overlap.

In the two failures that resumed, L1 lost load while its
phase still indicated stance. At +5 ms it first stayed
below 0.5 N on a 20 ms mean at 39.965 s, 20 ms before the
next scheduled release. Its commanded world Z was about
7.5 mm above the remembered plane. At −10 ms it lost
load around 40.010 s, again about 20 ms before the planned
release. L3 still carried about 6 N before that edge.
After the edge, the passing runs were able to exchange
load through R3 and L2 while L1 carried much of the other
side. R1 cleared in both passing runs after, rather than
before, the next scheduled group began.

The first test protected the next group at its planned
release. It kept recently observed feet in stance and
used actual R1 clearance and the live exclusion gate to
authorize their later release. Grounded FK within 1 mm
and a 20 ms contact grace could preserve the stance
command through short observation dropouts. The centered
route continued to clear every swing. L3 lost observed
contact during the hold, and R2 and L1 rejoined after R1
was clear. At −10 and +5 ms, L1 had already lost observed
contact and could only enter on the grace. Both then lost
L1 again and canceled R1. Holding just L1 or just L3 at
+5 ms gave the same failure class. At +10 ms the pause
still timed out before any receiving-foot reservation
could help.

A second test captured L1's live contact point when R1
regained authorization with a short forecast reserve. It
limited the stance target to the remembered ground height
or a 3 mm depth and optionally moved its horizontal
target toward the measured support point by up to 8 mm.
Existing IK, reach limits and support authorization
remained in use.

At +5 ms, the height-only versions still canceled R1.
Adding the horizontal correction retained observed L1 contact
through the next group release and cleared 273/273 swings.
R1 cleared 20.34 mm and first exceeded 2 mm on successive
samples at 40.065 s, 190 ms after resumption. TRIPOD
collection was 98.5%. In the 110–180 ms window after
resumption, L1 averaged 4.99 N versus 1.81 N for the
height-only 3 mm trial. R1 averaged 2.74 N versus 6.44 N
and its live gate stayed open for all 70 ms instead of
40 ms. The later scheduled releases still needed live
authorization. This supports preserving physical
stance delivery before trying to reserve its phase.

One common test policy used a 360 ms budget for the
grounded R1 wait, the 8 mm L1 horizontal correction with
a 3 mm depth cap target, and a protected release for the
next group. The corrected runs cleared 273/273 swings at
every timing, over 12,000 physics samples per replay:

| TRIPOD request offset | R1 scored clearance | TRIPOD command collection |
| --- | ---: | ---: |
| −10 ms | 18.45 mm | 98.2% |
| −5 ms | 19.65 mm | 99.5% |
| 0 ms | 19.56 mm | 99.6% |
| +5 ms | 20.34 mm | 98.5% |
| +10 ms | 22.64 mm | 99.3% |

The 360 ms case at +10 ms got its initial authorization
after 325 ms of hold. Extending that wait without the L1
stance correction still missed R1. At +5 ms, the same
grounded R1 pause and L1 correction without reserving the
next group's release also missed. The successful runs
preserved the control's peak planar speed of 0.236 m/s
and recorded zero held or unsupported samples. At the
four timings already cleared with a 320 ms cap, the
common budget reproduced the earlier physics digests.

The result covers the five neighboring timings of one
prepared route. Selection still uses the named support
group and the earlier scoped L3 and L1 treatments. The
combined changes stayed in the replay binaries.

The baseline census, build sources and per-route traces are
in `D:/hexapod-wsl-recovery/handoff-20261114/r1-resume-reservation-20261117`.

### Select support from live WAVE-to-TRIPOD events (2026-11-17)

The test-local selector records the last observed planted
toe when a WAVE foot starts swing. At the actual gait
request it selects the most recent inherited swing. Two
clear samples and two subsequent contact observations
identify its touchdown. The paired leg is the existing
same-row contralateral leg. Its first scheduled release
defines the prospective supporting group from the gait
state. Maintaining a stance target through short observation
dropouts does not replace the support estimator's contact
evidence. Actual re-release still requires live authorization.
The 8 mm horizontal and 3 mm depth limits use the existing
reach projection. The fixed supporting foot, swing leg,
cohort and controller timestamp are absent from this
selection. The prepared test still uses the scoped L3
and L1 preload relief from its matched control.

All five timing variants of the prepared route cleared
273/273. Each reproduced the exact physics digest of
its original fixed-leg comparison. At all five requests
the selector found L1's touchdown and R1's subsequent
swing, and the relevant held feet matched the previous
action. In the outer timing offsets extra feet were
still nominally in stance when the group was recorded,
but they did not produce additional changes in the
physics trace.

A second build reset the event state and measured anchor
on each transition. With the scoped preload changes
disabled, six standalone matched routes passed in both
modes:

| Route | Active clearance | Observed effect |
| --- | ---: | --- |
| Nominal | 273/273 | 5 ms L2 wait |
| WAVE-to-TRIPOD −20 ms | 273/273 | 10 ms L2 wait |
| WAVE-to-TRIPOD +20 ms | 273/273 | No physics change |
| RIPPLE-to-WAVE −55 ms | 272/272 | No physics change |
| RIPPLE-to-WAVE −65 ms | 273/273 | Full reservation with R2 as support, L2 as the interrupted swing and R3 held |
| Bursts | 67/67 | No physics change |

The bursts contain two requested WAVE-to-TRIPOD transitions.
Only one met the observer's transition conditions, and
the command adjustment stayed inactive. The −65 ms route
gives independent active coverage with different legs.
An identical repeat reproduced its full physics digest.
The reset-capable build also reproduced the prepared
center route's original digest.

In the −65 ms case, TRIPOD progress rose from 98.7% to
99.5%. Peak penetration rose from 1.71 to 2.08 mm within
the existing 3 mm gate. L2's scored clearance moved
from 26.98 to 26.66 mm. R3's effective release moved
from 39.430 to 39.545 s. Its first two samples over
2 mm came 275 ms after release, versus 105 ms in the
control. R3's scored clearance fell from 24.78 to
3.39 mm. Its load at the issued release rose from
0.37 to 2.71 N and its remaining actual planned
swing decreased from 535 to 430 ms. The full
reservation can compress the returned foot's useful
swing, even while the route passes.

The return audit reproduced both matched physics digests
with diagnostics enabled. At the R3 release on the −65 ms
route, the reservation projected 346 ms of remaining swing
and the actual planned swing lasted 430 ms. The kinematic
estimate for the nominal apex and landing, using the
existing joint rate limits, was 480 ms. The apex alone
required 198 ms from issued joints and 196 ms from observed
joints. A reachable vertical waypoint 18 mm above remembered
ground estimated 124 ms of travel from issued joints. These
estimates omit live contact loads. The nominal remaining
phase by itself did not establish room for the returned
foot to lift and land.

The next replay faded the opening horizontal target from
the last issued world XY point to the nominal trajectory.
It kept nominal vertical targets, existing reach and rate
limits, and live release checks. On the independent −65 ms
route the same R3 release still occurred at 39.545 s.

| Opening blend | First of two consecutive samples above 2 mm after release | R3 scored clearance | Scored swings | TRIPOD command collection |
| --- | ---: | ---: | ---: | ---: |
| Off | 275 ms | 3.39 mm | 273/273 | 99.5% |
| 55 ms | 215 ms | 9.00 mm | 273/273 | 98.8% |
| 95 ms | 200 ms | 10.07 mm | 273/273 | 98.2% |
| 135 ms | 190 ms | 10.03 mm | 272/272 | 98.2% |

All four passed the existing screen with zero held or
unsupported samples and at most 2.09 mm penetration.
The 135 ms case completed one fewer L3 swing before
walk ended. On the prepared center route, 95 ms also
cleared 273/273 with zero held or unsupported samples
and unchanged peak penetration of 0.67 mm. For the three
returned feet there, the scored clearances moved from
12.43 to 16.75 mm (L3), 13.90 to 13.50 mm (R2), and
10.91 to 11.51 mm (L1). The R3 result provides evidence
that opening horizontal travel competes with lift. The
95 ms test still recovered only part of the clearance
lost to reservation and changed the command-collection
result. Keep the opening blend in the replay experiment.

Sources, matched scenario configurations, per-foot traces
and scorecards are in
`D:/hexapod-wsl-recovery/handoff-20261114/event-support-reservation-20261117`.

### Budget the held foot's return before reserving support (2026-11-17)

The replay forecast uses the last issued joints and the
body planner's lift and landing waypoints. The return
budget includes joint travel through lift and descent,
plus an arrival tick. A second forecast projects the planted point into
the body frame after the possible hold using the measured
twist. Both forecasts are kinematic. Existing observed
support and live release authorization still govern liftoff.

On the independent −65 ms route, R3 entered the reservation
with 637 ms of raw scheduled swing and an estimated nominal
requirement of 323 ms. The constant-twist projection through
the configured 250 ms hold put the outgoing foot outside the
reachable IK workspace. At the first authorized swing
command, 341 ms remained on the scheduler's clock. The
nominal fit required 478 ms, and the shortest candidate
required 409 ms. The first-command sample comes one tick
after the reservation's release event. The candidate
correctly stayed inactive and reproduced the control trace,
including R3's 3.39 mm clearance.

The shorter path used a vertical-first waypoint targeted
18 mm above the release-time ground plane, a touchdown on
that plane, and the nearest reachable landing that fit
without removing more than half the horizontal stroke.
It reused the existing directional rate limits and
trapezoidal fitter. The policy refit at the first
authorized command using the last issued joints and
remaining time. An earlier test logged a fit at the
scheduler release while the command still used stance
kinematics. Its physics digest showed the fitted path
had never been executed. The results below use the
first-command version.

The deferral policy rechecked the return budget during the
hold and deferred the original receiver's swing for the
current cycle only while it and the prospective held foot
still reported contact. The archived controls all cleared
273/273, and rebuilt controls on the center and independent
routes reproduced the original physics digests exactly.

| Route | Shorter swing | Defer on return-budget expiry |
| --- | ---: | ---: |
| Independent −65 ms | 273/273, exact control digest | 272/273, L2 |
| Prepared −10 ms | 273/273 | 272/273, R1 |
| Prepared −5 ms | 274/275, L1 | 272/273, R1 |
| Prepared center | 274/274 | 272/273, R1 |
| Prepared +5 ms | 273/273 | 272/273, R1 |
| Prepared +10 ms | 274/275, L1 | 272/273, R1 |

All runs completed 12,000 physics samples each, with
zero held or unsupported samples and peak penetration
at or below 2.09 mm. Command progress passed in every
case. On the prepared center, the fitted L1 path needed
310 ms against 402 ms available. Physical clearance
fell from 10.91 to 1.26 mm and loaded time in mid-swing
rose from 15 to 90 ms. L1 never exceeded 2 mm for two
consecutive samples with the fitted path. Its requested
clearance at 220 ms was 9.52 mm above the live support
reference versus 31.29 mm for the nominal path. The
body-relative fit had also lost height against the live
ground reference. TRIPOD collection fell from 99.55%
to 98.95%. The shortened path therefore failed to preserve
clearance even where its joint deadline was feasible.

A separate replay assessed the upcoming exchange before
issuing the original receiver's first swing command. It
used a travel estimate to receiver apex and the projected
held-foot reach. On the independent route it deferred L2
before release, but R1 then missed clearance in the same
exchange. The route cleared 276/277. The prepared center
reproduced its control. Early deferral can avoid an
interrupted swing but still changes support available
to the rest of the group.

Both policies stay test-local. The executable paths,
runner, joined traces and machine-readable scores are in
`D:/hexapod-wsl-recovery/handoff-20261114/event-support-reservation-20261117/admission-budget`.

### Preserve the return swing through observed touchdown (2026-11-17)

A simulation replay now previews the receiver and the
following support group on the same controller clock.
The first preview records scheduled releases and projects
joint travel from the issued pose. Several projected
starts were outside IK reach under constant twist, so
this preview remains diagnostic. At an authorized
return, the candidate recomputes lift and landing travel
from the latest issued joints. If the required slot
exceeds the time left, it can restore a limited amount
of swing time, up to the current full swing duration and
250 ms of additional time. The requirement adds a 40 ms
servo-response allowance to the directional travel
bound. The live support gate owns release, and time can
pause before observed unload when the gate closes.

The first comparison extended time with the existing
body-relative trajectory. It passed both routes, but R3
took 995 ms from command to touchdown against a 519 ms
planned slot. The center route did not record completed
touchdown before the observer's planning window closed.
Adding a world vertical reference made the trajectory
follow the same ground plane as the body moved. The
profile rises from the last issued height to the planned
apex, then descends to the remembered ground height.
The nominal horizontal trajectory and existing reach
projection and command-rate limits still apply.

At the −10 ms timing, the observer's admission window
expired mid-swing. The first implementation stopped
advancing the clock but kept its ground target, causing
eight clearance misses in L1. Separating enrollment
from active return lifetime fixed that leak. An active
return ends on two contact observations after its slot,
or clears its state at a bounded timeout or loss of
valid observations. The score also requires two clear
samples during the flight before counting a confirmed
return. The live gate continues to assess all departures.

The corrected combined replay cleared 273/273 swings
on each route, with one confirmed extended return per
route and no expiries. Both rebuilt controls reproduced
the corresponding archived physics digest exactly.

| Route | Returned foot | Clearance, control → combined | Mid-swing contact, control → combined | TRIPOD command collection, control → combined |
| --- | --- | ---: | ---: | ---: |
| Independent −65 ms | R3 | 3.39 → 18.76 mm | 35 → 20 ms | 99.48 → 97.68% |
| Prepared −10 ms | L1 | 11.52 → 27.20 mm | 25 → 0 ms | 98.20 → 97.44% |
| Prepared −5 ms | L1 | 11.97 → 19.75 mm | 15 → 0 ms | 99.48 → 98.89% |
| Prepared center | L1 | 10.91 → 19.79 mm | 15 → 0 ms | 99.55 → 99.39% |
| Prepared +5 ms | L1 | 12.92 → 21.07 mm | 20 → 0 ms | 98.47 → 98.44% |
| Prepared +10 ms | L1 | 10.76 → 21.09 mm | 10 → 0 ms | 99.27 → 99.26% |

The six routes completed 72,000 physics samples with zero
held or unsupported samples and at most 2.07 mm penetration.
Completed extended swings lasted 485–585 ms from the first
swing command through touchdown confirmation. Existing swing trajectory
and support exchange preview CTests also passed.

The 120 s run with an earlier second TRIPOD request
reproduced the standalone physics digest through its first
60 s. It registered two transitions and one extended return.
All three clearance misses occurred in the second WAVE
segment before its TRIPOD request. The matched control
stopped at approximately 94.5 s with a native fusion
validity fault. A longer run using the original second
request also admitted only one extended return. Two active
reservations in one run remain an open qualification item.

The test-local sources, comparison runner, machine-readable
scores and compressed traces are in
`D:/hexapod-wsl-recovery/handoff-20261114/event-support-reservation-20261117/shared-exchange`.

### Integrate the bounded return in the native simulation controller (2026-11-17)

`ControlPipeline` owns the WAVE-to-TRIPOD exchange state and
applies the requested phase before the stability check.
`TripodSupportExchange` consumes the live decision after
that check. `BodyController` provides the previous sample's
lift and landing waypoints and owns the ground-height
reference. Each controller instance owns both lifetimes.
Bus or observation loss, incompatible gait or recovery,
clock discontinuity, and bounded return expiry clear the
relevant state. The contact grace preserves a stance target.
A release still needs observed contact and the live gate.

The option defaults to off and requires the native gait
handoff screen with simulated joint feedback. The server
reads `HEXAPOD_NATIVE_TRIPOD_BOUNDED_RETURN=1`. From the
repository root, the normal qualification runner can select it.

```bash
python3 scripts/qualify_gait_handoffs.py --case ripple-wave-65-early \
  --shared-landing --tripod-bounded-return --keep-traces \
  --output /tmp/hexapod-tripod-return-check
```

The integrated server reproduced the bounded prototype's
physics digest on the independent −65 ms route, including
R3's confirmed return and 273/273 cleared swings. The
switch-off run reproduced the archived screen-off digest.
Nominal and WAVE-to-TRIPOD +20 ms passed 273/273 and
reproduced their existing event-selection digests with
zero extended returns.

A separate replay binary added only the archived scoped
L3 and L1 preparation to the integrated controller. All
five prepared timings reproduced the bounded prototype's
physics digests and cleared 273/273 swings. Each delivered
one confirmed extended return. The dated preparation
commands remain fixture-local.

The `tripod_support_exchange` CTest feeds two active
exchanges to one controller instance with different
roles and an intervening gait. It checks live release
refusal, following-release coverage, two contact samples,
stale previews, loss of simulated position evidence,
timeout and clock rewind. This is deterministic coverage
of the controller lifecycle. The continuous physics
qualification still needs two actual extended returns
in one replay. `swing_trajectory` and
`support_exchange_preview` also passed.

The integrated replay scores and fixture build are in
`D:/hexapod-wsl-recovery/handoff-20261114/event-support-reservation-20261117/integrated-exchange`.

### Require support and travel evidence for release (2026-11-17)

The physics bridge declares contact availability with each
accepted sample, including six clear contacts. The estimator
carries that declaration. For legacy streams, a positive
contact establishes availability until fusion resets; an
all-clear cold start has unknown availability. The support
hull excludes disabled legs and uses planned stance as a
fallback only when contact evidence is unavailable.

At the ordinary liftoff boundary, the controller evaluates
the individually approved candidates against one remaining
support hull. Each accepted departure removes its support
for subsequent candidates. A release needs three remaining
points and the configured clearance. A rejected group
departure stays pending through its scheduled swing while
the foot remains supported. Already-approved feet that
still report contact beyond the boundary are excluded
from the hull for new departures. Applying the first
version's gate to late swings generally produced drag and
an early fusion stop at 16.2 s. The retained gate admits
new approvals and rechecks previously refused group
departures.

A borrowed TRIPOD foot commits release only when its
fresh joint-travel budget fits the nominal or bounded
extended slot. Missing or oversized plans retain stance
and can be retried before the release window closes.
After actual flight, two contact observations at return
completion record touchdown. An attempt that stays
grounded retires as a missed lift and keeps the foot
available as support.

Six targeted CTests passed. Their coverage includes an
all-clear physics sample, a disabled contacting leg,
simultaneous individually feasible departures with an
infeasible combined support set, a zero-margin request
with only two remaining contacts, stale travel previews
and missed lift. The nominal and independent physics
routes reproduced the archived traces with 273/273 swings.
The independent default-off control also matched. All
five scoped prepared timings cleared 273/273 swings with
one confirmed extended return each and zero held or
unsupported physics samples. Four matched their archived
traces. At −5 ms, the physics trace first diverged in the
following TRIPOD exchange; command collection went from
98.89% to 99.19% and peak penetration from 2.07 to
2.09 mm, within the existing gates.

Replays are saved in
`D:/hexapod-wsl-recovery/handoff-20261114/event-support-reservation-20261117/support-authorization`.

### Continuous WAVE-to-TRIPOD exchange (2026-11-17)

The tracked `double-exchange` fixture completes 55.5 s of native
lockstep and confirms two extended returns without stopping or
resetting the plant. Its first 9,100 physics samples match the
independent −65 ms route exactly. The second WAVE starts at 45.500 s
and switches to TRIPOD at 47.520 s. The +0.40 rad/s second TRIPOD
yaw command cleared **264/264** swings with 1.62 mm peak penetration,
at least 80.74% command collection in every segment, and zero held or
unsupported samples. A repeat reproduced the full physics digest.
The +0.45 rad/s neighbor also cleared 264/264 with two confirmed returns.

| WAVE→TRIPOD | R3 slot, remaining → fitted | R3 release → touchdown | R3 clear / loaded samples | Next group → loaded supports | Next support margin |
|---|---|---|---|---|---|
| 39.000 s | 346 → 519 ms | 39.545 → 40.125 s | 62 / 3 | R3/L2/R1 → L3/R2/L1 | 89.7 mm |
| 47.520 s | 387 → 425 ms | 48.120 → 48.550 s | 40 / 4 | L3/R2/L1 → R3/L2/R1 | 89.1 mm |

Both exchanges used R2 as the inherited anchor and L2 as the receiver.
The first following group included R3's next departure, so R3 cannot
also be counted as support. After the second return, R3 was among
the three loaded feet at the next release just 10 ms later. The
two groups cleared 15.6–24.2 mm and 20.6–34.6 mm, respectively.
They had about 690 ms and 753 ms of scheduled swing time.
The largest cumulative issued travel on one joint was 2.16 rad
(L2 tibia) and 2.41 rad (L3 tibia); all six departing legs reached
4.00 rad/s on at least one joint command. These are retrospective
trajectory measurements. Scheduled time alone does not establish
how much joint travel would fit a changed command.

The +0.20 rad/s comparison could select L2 without holding R3:
its release boundary occurred 15–20 ms after L2 selection, before
the 25 ms receiver-wait predicate. At +0.35 rad/s the second hold
armed, but no extended slot was issued and the route cleared 261/261.
The scorer distinguishes an extension from either case. It requires
a distinct reserve, command, and touchdown in each exchange,
including consecutive independent simulator samples of manifold-free
flight and loaded touchdown. Rejecting one return with its manifold
kept active confirmed that a controller `flew=1` marker alone cannot pass.

On the same tracked command stream with bounded return off, native
fusion stopped at 48.475 s with an unavailable completed height and
velocity sample. That comparison cleared 232/234 scored swings
before stopping. The ordinary independent replay still passed
273/273 with the screen on, and the three focused exchange and
swing CTests passed. Production settings and existing gates are unchanged.

Replays and saved traces are in
`D:/hexapod-wsl-recovery/handoff-20261114/event-support-reservation-20261117/two-active-exchanges`.

### Pre-release joint-travel forecast audit (2026-11-17)

From the repository root, with the server and simulator built:

```bash
python3 scripts/qualify_gait_handoffs.py --case double-exchange \
  --shared-landing --tripod-bounded-return --tripod-travel-audit \
  --keep-traces --output /tmp/hexapod-tripod-travel
```

The shadow audit uses the existing nominal swing planner and directional
command-rate limits. It logs the two-waypoint trapezoidal slot and a
21-point sampled path with the current pose and swing demand frozen.
It joins forecasts at 25 and 75 ms before each following release to
the held and subsequently issued joint commands. The issued-path lower
bound sums, over command steps, the largest of the three directional
joint travel times per step; joint motion can run in parallel. Neither
floor estimates loaded motor capability or predicts physical touchdown.

| Following release | Leg | 25 ms preview slot | 25 ms sampled floor | Issued-path floor | Issued window |
|---|---|---:|---:|---:|---:|
| 40.735 s | R3 | 304 ms | 341 ms | 518 ms | 770 ms |
| 40.735 s | L2 | 528 ms | 513 ms | 654 ms | 770 ms |
| 40.735 s | R1 | 388 ms | 395 ms | 540 ms | 770 ms |
| 48.560 s | L3 | 389 ms | 539 ms | 611 ms | 640 ms |
| 48.560 s | R2 | 210 ms | 280 ms | 557 ms | 640 ms |
| 48.560 s | L1 | 485 ms | 572 ms | 574 ms | 640 ms |

The two-waypoint slot was optimistic by 89–347 ms. Dense sampling of
the frozen path improved the two-waypoint floor for all six legs at
the 25 ms lead, but undershot by up to 277 ms there and 343 ms at 75 ms. The second
following group was at the command-rate cap for 105–120 of 128
ticks; none crossed it. L3's realized window was just 29 ms longer
than its rate-only path bound, despite the 753 ms estimate at release.
There is no evidence here for increasing stride or the rate cap.

R2's final requested Cartesian target shifted 77.6 mm from the last
stance tick to the first swing tick (71.9 mm along body X and 29.1 mm
up). The stance workspace clamp was active on the former tick. This
was a target change, not physical foot travel. The gap and subsequent
changes in the landing target are candidates for the missing travel in
the static forecast. Isolate the takeoff mismatch before trying a
larger lookahead or fitting a blanket safety factor.

The L2-anchor/R2-receiver mirror exercised an independently confirmed
L3 return: 388→427 ms fitted slot, 10.9 mm middle clearance, and four
loaded feet at L1's following release. That route (second TRIPOD yaw
−0.50 rad/s) remains unqualified. It had an earlier R1 WAVE graze of
0.53 mm and no first extension. The shorter mirrored routes scored up
to 207/207 but did not need an extended return. The earlier prepared
L1 returns remain separate evidence; there is still no passing
unprepared two-return route with different roles.

The audit replay passed 264/264 and reproduced the prior full physics
digest. The three focused swing and exchange CTests passed. See
`tripod-sampled-travel-audit`, `role-full-29935-0.50` and
`role-short-*` in the saved replay directory above. The forecast has
no controller authority and no production settings or gates changed.

### Start TRIPOD swing from the last issued stance pose (2026-11-17)

The ordinary-swing screen takes the last issued joint targets through
FK at an authorized release. It applies a smooth Cartesian offset on
the first half of swing, zero at the nominal apex, with the existing
reach projection. The nominal landing, support authorization and
command-rate limits are unchanged. This is simulator-only and excludes
held/delayed releases and bounded returns, which have their own clocks.

The all-release trial removed the first target discontinuity on 72
eligible swings, but changed the subsequent WAVE contact history.
Both routes cleared 192/195 scored swings and stopped at 39.410 s with
a native fusion validity fault around 0.25 m/s; no held samples.
The switch stays off by default.

A separate run admitted the change only at the 48.560 s release of
L3/R2/L1 after the second confirmed return. The unchanged prefix keeps
the same support geometry and plant state through that decision.
The first changed physics sample was at 48.570 s, two ticks later.

| R2 after second return | Screen off | At 48.560 s only |
|---|---:|---:|
| First Cartesian command distance from prior issued pose | 77.6 mm | 0 mm |
| Largest subsequent target step in the first 100 ms | 72.2 mm | 8.4 mm |
| First issued joint step, largest axis | 20 mrad | 0 mrad |
| Rate-only lower bound of issued joint path | 557 ms | 498 ms |
| Sampled projection shortfall, 25 ms lead | 277 ms | 227 ms |
| Middle-swing clearance | 20.6 mm | 12.2 mm |
| Time to first 1 mm clearance | 130 ms | 230 ms |

Both extended returns and all 264 swings passed in the scoped run.
The scoped path cleared with 1.62 mm peak penetration, zero held or
unsupported states and at least 80.74% segment command collection.
The shorter issued path improved R2's travel margin while delaying
physical lift. The forecast remained optimistic. At 25 ms lead,
shortfalls grew from 72 to 239 ms
on L3 and from 2 to 81 ms on L1. Initial-pose continuity and an accurate
forecast are separate properties.

Admitting the identical screen only at the earlier 40.735 s release
also removed the first joint step, but finished 263/264, with an L1
graze in the second WAVE and no second extension. The two targeted
runs show that smooth takeoff can be useful while changing future
support timing. A time-selected replay is a causal probe, not a
runtime selection rule.

To reproduce the passing scope, add
`--tripod-issued-start --tripod-issued-start-at-ms 48560` to the audit
command above and use a new output directory. The scorer requires the
requested release to be exercised. A rerun reproduced the full physics
digest and exactly three entries at the selected tick. The three
focused swing and exchange CTests passed. Saved runs:
`issued-start-control-v1`, `issued-start-candidate-v1`,
`issued-start-at-40735`, `issued-start-at-48560` and
`issued-start-repeat-at-48560`.

### Separate lift from horizontal swing entry (2026-11-17)

`--tripod-lift-first` keeps the last-issued pose at release, splits
the offset along the measured gravity-up direction, and removes a
below-nominal vertical offset by the first quarter of swing. The
remaining offset fades by the apex as before. Above-nominal offsets
keep the original timing; the experiment does not accelerate descent.
The forecast and executed path share the new offset shape. Support
authorization, the nominal landing and command-rate caps are unchanged.

| R2 at 48.560 s | Original | Issued start | Lift-first issued start |
|---|---:|---:|---:|
| First target step from prior issued pose | 77.6 mm | 0 mm | 0 mm |
| Largest subsequent target step in first 100 ms | 72.2 mm | 8.4 mm | 7.9 mm |
| Time to first 1 mm physical clearance | 130 ms | 230 ms | 160 ms |
| Middle clearance / time loaded in middle | 20.6 mm / 0 ms | 12.2 mm / 35 ms | 24.0 mm / 0 ms |
| Rate-only issued joint path bound | 557 ms | 498 ms | 534 ms |
| Sampled forecast shortfall at 25 ms lead | 277 ms | 227 ms | 98 ms |

The late scoped run passed 264/264 swings and confirmed both extended
returns. Peak penetration stayed 1.62 mm, minimum segment collection
80.74%, and held/unsupported samples zero. L3/R2/L1 lifted with all
three opposite feet loaded. Those roles reversed at the next group
release (49.185 s); all three newly planted feet carried load and
the outgoing group cleared 24.7–29.0 mm. The unchanged issued-start
comparison reproduced its archived digest on the new build.
Lift-first buys 70 ms back on R2 but still takes 30 ms longer to lift
than the original. R2's forecast is closer, while L3 still has a
261 ms shortfall on the same release. It remains an observation.

The 40.735 s scoped run completed 260/261 with no second extended
return. Its R1 clearance miss was 0.005 mm at 47.865 s. Applying
lift-first to all releases cleared 172/175 scored swings and stopped
at 34.425 s on native completed-state validity. These are distinct
support histories, so the late scoped improvement alone cannot select
a general release policy.

The earlier scoped trace exposes a second discontinuity inside
swing. At 40.820–40.825 s, L2's scheduled phase went 0.125→0.132,
but the phase actually used went 0.980→0.132 as contact state
changed. The target moved 47.3 mm in one tick while its landing
waypoint moved less than 1 mm. The unmodified R2's 72.2 mm jump
after release also coincides with this kind of phase reversal.
The discontinuity is in the contact-to-trajectory clock, in addition
to the distinct stance-to-swing start mismatch.

`--tripod-entry-phase-hold` uses the existing early contact-phase
guard only during the seeded ascent. At 40.735 s it removed the
L2 phase reversal and reduced the largest first-100-ms step from
47.3 to 9.0 mm. This did not restore the second exchange: the full
route cleared 266/267 with a 0.56 mm L1 graze on the second WAVE.
At 48.560 s the guard made no physics change, as lift-first already
avoided that early phase jump. Leave both experiments default-off.

The 48.560 s lift-first repeat reproduced the full physics digest.
All four focused contact, swing, and exchange CTests passed.
To reproduce, add `--tripod-lift-first` to the scoped issued-start
command above. Saved runs: `lift-first-reference`, `lift-first-at-40735`,
`lift-first-at-48560`, `lift-first-repeat-at-48560`, `lift-first-global`
and `lift-first-phase-at-*`.

### Require observed flight before touchdown owns the clock (2026-11-17)

The scoped lift-first swing can now use `--tripod-flight-gated-touchdown`
instead of the fixed phase guard. It looks for two consecutive
contact-free samples at least 2 mm above the remembered support
height in the measured FK frame. After that, two consecutive contact
samples after the scheduled apex latch touchdown for the rest of that
swing. Duplicate samples and gaps cannot satisfy the evidence check.
Physical contact handling, support checks, the nominal swing clock,
and the existing bounded late ground search are otherwise unchanged.
Without flight, the planner cannot mistake a planted foot for a
completed swing. There is no new wait or extension of the schedule.

In the two scoped replays, all six admitted feet progressed through
ascent, observed flight, and touchdown. Independent physics records
agree that the two samples qualifying each flight had no foot
manifold, and that each touchdown had two contacts. Before touchdown
the applied swing phase exactly followed the scheduled phase.
The late scope passed **264/264** with both extended returns, peak
penetration 1.62 mm, minimum segment collection 80.74%, and no held or
unsupported samples. R2 retained its zero initial step, 160 ms to
first clearance and 24.0 mm middle clearance. The four focused CTests
passed, including evidence freshness, early recontact, ground search
without flight, and the latched response to a contact flicker.

The earlier scope passed **265/267**, with no second extension. Its R2
miss at 45.735 s and L3 miss at 46.020 s are in the following WAVE,
after the flight-owned swing had already finished. L2's early target
jump stayed at the smaller 9.0 mm seen with the fixed guard. The
same-build fixed-guard control reproduced its archived physics digest.
This supports the local clock contract but not general promotion.

The two WAVE traces expose distinct failure modes:

- Fixed-guard control, L1: a replacement fit against 433 ms of
  scheduled time (375 ms minimum), but planned stance ended the
  slot after 190 ms. Predicted clearance was 11.27 mm; realized
  middle clearance was 0.56 mm. The handoff's phase is moving
  relative to the nominal-duration estimate; fitted time was not
  a reservation.
- Flight-owned entry, L3: the new candidate fit a 157 ms estimate and
  ran for 160 ms. At release the foot still bore 4.31 N. The
  independent free-joint predictor expected 5.35 mm clearance;
  the loaded plant achieved 0.007 mm. R2 missed separately on the
  nominal fallback; it had no fitted candidate and a support hold
  interrupted the swing.

A same-build comparison declined to execute replacement plans on
any contacting foot and retained the existing Cartesian fallback.
The stock route was byte-for-byte unchanged (no replacements declined).
On the earlier flight-owned route it declined only L3: that swing
improved from 0.007 to 0.577 mm, still below 1 mm; second-WAVE
collection fell to 69.87%, and the second extension stayed absent.
With the fixed guard, it declined L1 and L3, moved the clearance
misses to R2/L3, and cut second-WAVE collection to 64.53%.
These results rule out contact-free admission alone as the fix.
The temporary WAVE switch was removed; the normal admission policy
and production defaults are unchanged.

The final build reproduced the full late flight-owned physics digest.
Saved runs: `flight-owned-at-40735`, `flight-owned-at-48560`,
`flight-owned-repeat-48560`, `flight-owned-fixed-hold-control`
and `contact-free-wave-*` in the continuous replay directory.

### Give fitted WAVE swing time a scheduler reservation (2026-11-17)

`--wave-slot-reservation` passes fitted time from the body planner
back to the scheduler in native TRIPOD→WAVE replays. A claim must
arrive on the next tick after the authorized replacement began.
The scheduler can own one slot at a time, up to the existing
500 ms fit limit. It checks the current lift authorization and
measured support hull on each tick, with three other contacting
feet required. It excludes feet already scheduled to depart
unless they are held in stance. A lost claim, support loss, clock
gap, gait change or recovery revokes the slot; none of the existing
holds are cleared to achieve the deadline. The reservation rules
are independent of the free-joint clearance predictor.

The unaffected stock route remained **264/264**, with both
extended returns and the same physics digest. On the earlier fixed
ascent-guard replay, L1 booked 433 ms, crossed the planned stance
boundary at 190 ms, and ran for 270 ms before the live support
check ended the claim. Its middle clearance improved from
0.56 to 1.46 mm without changing the 1 mm gate. At cancellation,
R2 was already airborne and L2 had lost observed support. The cruise
completed with **267/270** clears and no second extension, despite
88.63% second-WAVE collection (77.53% without reservation).

On the flight-owned replay, L3 exercised a separate full-time,
loaded case. Its booked 157 ms ran for 160 ms, with the same 4.31 N
release load and roughly 0.007 mm middle clearance. The route
remained **265/267**, still without the second extension.
The timing contract therefore addresses the early truncation,
but does not validate the free-joint lift prediction under load.

`--wave-slot-audit` joins plan and execution markers to the
independent physical trace. `result.json` reports time booked and
executed, predicted middle clearance, contact and normal load at
release, plus the scored swing. It can also be used without the
reservation to retain the identical baseline policy. The audit
does not add or loosen any gate.

Saved runs: `wave-slot-stock`, `wave-slot-fixed` and
`wave-slot-flight` in the continuous replay directory.

## Batch A35 — actuator-aware swing execution (2026-11-19)

`HEXAPOD_WAVE_SWING_EXECUTION=1` is default-off. The first cut held a WAVE
foot in planned stance for the whole stability hold and then slowed tau by
the full joint-path time plus the servo budget. Both aborted the route: the
stance latch stopped the delayed-swing release, and a tau that could not
finish inside the slot left the next gait above 0.25 m/s.

The corrected controller leaves the existing stability hold and delayed
release in place. A joint-rate path longer than the slot stays on the
schedule. Spare time leads the ascent by at most the 25 rad/s servo budget
(80 ms lag and 0.20 rad of trail) and that lead is gone at touchdown. The
per-joint clamp is unchanged. Placement, membership, and unload-hold stay unset.

Scored again on `05_long_walk_feasible_health.toml` with the A19 five flags.
The route finishes, server exit 0, peak planar speed 0.245 m/s. Reverse WAVE
(30–39 s) cleared 38/42 swings above 1 mm. Collection there is 0.827, above
the A19 80.5% mark. The four misses are leg 5 at 34.965 s (0.00 mm, 5.68 N,
115 ms of stance kinematics), leg 0 at 32.100 s (0.28 mm), and leg 3 at
35.890 s and 38.500 s (0.35 mm and 0.41 mm). 38/42 is below the A19 37/40
rate, and the leg 5 sample is a loaded mid-swing hold. **Do not keep.** The
flag stays default-off. Evidence is in
`/var/tmp/hexapod-wave-swing-execution-20261119-06`. The earlier abort is in
`/var/tmp/hexapod-wave-swing-execution-20261119-04`. The miss list and the
next changes are in
[PLAN_WAVE_SWING_EXECUTION.md](PLAN_WAVE_SWING_EXECUTION.md).

## Path forward

Keep the flight-owned TRIPOD replay as a control. Next, make a WAVE
replacement's promised slot explicit at the scheduler boundary and
compare it with the per-leg phase and support decisions during the gait
blend. Test a bounded reservation only when the remaining support can
cover the full interval. Independently validate liftoff against loaded
plant traces; the free-joint prediction can pass even when the real foot
remains planted and the clock fits. Neither a blanket contact check nor
retuning stride or speed addresses both failures.
The mirrored L3 return is a useful independent-role probe; clear the
earlier WAVE graze before using it as promotion evidence.

The replay policies are simulation opt-ins. Before considering broader
use, screen independent gait-transition timings and sustained walking.
Check measured landing slip, load and reach reserve through the following
release. The late-stance anchor's 60 mm limit came from these replay
comparisons. The
[redesign document](LOCOMOTION_PIPELINE_REDESIGN.md#a-shared-landing-reference-for-swing-and-stance-2026-11-11)
records the proposed ownership and feedback. The visualiser work is in
[`docs/VISUALISER_CONTROL_ROOM_CAMPAIGN.md`](VISUALISER_CONTROL_ROOM_CAMPAIGN.md):
the observation-panel comparison against a saved `joints` trace (U4), then
the WSLg click paths (U2 layout, U3 command round trip) once a window can
take input. A full `./scripts/verify.sh` and a long soak stay available and
do not depend on the visualiser.

Historical execution order:

1. **Batch B (done 2026-11-09):** planted stroke / reach map and default-off
   middle/front placement screen. Placement improved isolated walks but failed
   A19-on; left default-off. A19 unset remains the WAVE floor.
2. **Batch F (opt-in landed 2026-11-09):** WAVE support-membership redesign
   behind `HEXAPOD_WAVE_SUPPORT_MEMBERSHIP_SCREEN`. Route completed but
   clearance 33/38 missed the ≥37/40 retain gate — keep opt-in only.
3. **Batch C (done 2026-11-09):** swing-transfer census on A11 default warranted
   an unload-hold screen; isolated walks gained progress but A19 clearance
   fell to 26/41 — leave `HEXAPOD_SWING_UNLOAD_HOLD_SCREEN` default-off.
4. **Receiver squat (scored 2026-11-09):** shortening every contacting foot
   aborted the route. Shortening only the contralateral prop finished the
   route, cleared the original front-left window, and left a later front-left
   swing at 4.16 N. `HEXAPOD_WAVE_RECEIVER_SQUAT_SCREEN` stays default-off.
5. **Slow overshoot bleed (scored 2026-11-09):** `HEXAPOD_WAVE_BODY_OVERSHOOT_SCREEN`
   lowers the WAVE stance at 5 mm/s while the body is more than 10 mm high.
   The route finished and the cleared count stayed 37, but the front-left
   load moved to 4.81 N one swing later. Leave it default-off. This track stops.
6. **Body-climb source (measured 2026-11-09):** normal force stays at body
   weight. The reverse-WAVE lean steps pose pitch to about −0.06 rad and the
   load centroid moves ~30 mm forward. Flipping that pitch sign
   (`HEXAPOD_WAVE_REVERSE_LEAN_SIGN_SCREEN`) finished the route, left the body
   14 mm high, and dropped clearance to 32/38 with a 5.78 N front-right hold.
   Do not keep. See “Open investigations.”

Visualiser items in batch A remain available in parallel; they do not change
the freeze.

## Design — WAVE support-membership redesign (batch F)

### Problem

Today `assessSupportState` admits a foot when
`raw_contact OR supportPhaseCanCarryLoad(phase, planned_stance)`.
`ConfirmedStance` always counts; `LostCandidate` counts only while planned
stance; Search / ExpectedTouchdown / Swing never count via phase alone.
**Airborne scheduled-stance receivers are non-members:** they get stance
kinematics and up to 14 mm receiving-support lowering, but the support
polygon and liftoff clearance treat them as absent.

Liftoff holds apply only in
`phase ∈ [duty ± liftoff_gate_phase_span]` (default ±0.07). When the window
ends, hold clears even if clearance is still negative (A15). That is why
“wait at liftoff for contact” (A34) never fixed the front-left mid-swing
hold, and why sticky/extra Z or forced hold release (A20/A30/A32) only moved
drag.

### Layered membership (proposed)

Replace the single `effective_support` bit with explicit roles (names
indicative):

| Role | Predicate (sketch) | Used for |
| --- | --- | --- |
| Load-bearing | raw contact and/or ConfirmedStance (tighten Candidate phases) | Actual margin, governor sparse checks, hull for tip risk |
| Hold-protected | stability hold ∧ (contact ∨ LostCandidate still carrying) | Keep outgoing foot in polygon while deliberately held |
| Pending receiver | planned stance ∧ !load-bearing ∧ known last contact Z ∧ height gap in `(0, gap_max]` ∧ time since stance entry `< T_recv` | Gate **predecessor** lift permission only — never inflate the hull as planted |
| Schedulable | `in_stance` | Cadence / delayed-swing bookkeeping |

Hard rule: pending receivers must **not** enlarge the convex hull as if
load-bearing (false security). Hard rule: they must **not** be invisible to
the predecessor’s lift gate (A15/A34 tension).

Also close the hole: `LostCandidate ∧ !planned_stance` under hold currently
drops membership while stance kinematics may still run.

### Bounded waits (replace window-only / uncapped Z / broad holds)

| Wait | Bound | On expiry |
| --- | --- | --- |
| Liftoff / early-swing hold while designated receiver pending | ≤ min(extended gate, ~one swing slot, existing load-phase budget) | Explicit recovery: cadence freeze / stand-in-place, or one documented skip-swing with score gate — not silent window release |
| Receiver lower | **14 mm hard cap** retained; optional A20-style extra lower only with tick/time budget and taper | Stop extra Z; never A32 cascade release |
| Pair / predecessor gate | One designated relation (WAVE order predecessor **or** contralateral same-row — choose in implementation and lock) plus max hold count | Broad “any airborne planned stance” is a known abort (A34) |

### Score gates before retaining any membership screen

Judge on the full WAVE segment of `05_long_walk_feasible_health.toml`:

- Route completes (no exit-1 / planar-speed abort).
- Clearance **≥37/40** (A19 floor); no new loaded mid-swing holds shifted to other feet.
- All six collection segments >70%; reverse WAVE collection not below A19 (~80.5%) without a written trade.
- Hold-count / duration histograms bounded (A34’s 338 holds = fail).
- Telemetry: counts of load-bearing vs pending-receiver vs false-member each tick.

### Files (implementation later, opt-in only)

- Membership: `support_assessment.{hpp,cpp}`; tests `test_locomotion_pose_and_stability.cpp`, `test_locomotion_feasibility.cpp`
- Holds / lift: `locomotion_stability.{hpp,cpp}`, `locomotion_feasibility.{hpp,cpp}`, `control_pipeline.cpp`
- Body / delayed / receiving: `body_controller.cpp`, `contact_foot_response.{hpp,cpp}`
- Order / load phase: `gait_scheduler.cpp`, `gait_params.cpp`
- Governor consumers: `command_governor.cpp`
- Docs: this campaign; `docs/ALGORITHMS_SERVER_LOCOMOTION.md` §18.3 when predicates land

### Explicit non-goals for batch F

- Raising the global 14 mm receiving-support cap unconditionally.
- Matched miss-window Cartesian leads or ascent-response compensators as retained levers.
- Physics-sim parameter changes.

## Design — planted stroke / reach (batch B, next execution)

### Goal

Recover usable planted stroke and body progress by mapping reach at the loaded
0.14 m stance height and screening a **small, default-off** middle/front
nominal placement shift. This is not a WAVE clearance screen.

### Already measured (A1–A3)

- Directional remaining reach and stance-entry reach; forward rear pair nearly
  empty (~0.1 mm live; ~2 mm at Z=−0.14 m nominal).
- Planted stroke used ≪ latched stroke; foothold loss at rear liftoff /
  pose+reach clip before plant.
- Sim motor envelope not the forward-stroke limiter.
- Early inward neutral screens (~0.50/0.45) only gained ~2–4% speed and were
  rejected as production.

### Still open

1. True **per-leg, per-direction workspace map** at 0.14 m (grid or ρ/ψ), not
   only along the live stroke direction.
2. Candidate nominal XY scored on **feasible stroke and support polygon /
   contact force**.
3. Opt-in middle/front placement shift with cadence, stride, height, actuators,
   and contact solver fixed; forward/reverse first, then lateral/turn.
4. Acceptance: less reach clipping, more measured stance stroke / body
   progress, unchanged support/lift/height gates; A19 WAVE non-regression.

### Concrete next steps (B1 → B3)

**B1 — Observation-only reach map at 0.14 m.**  
Sample `foot_reachability::{planarTravelToReachBoundaryM, footInReachAnnulus}`
per leg over body-XY (or polar) at Z=−0.14 m and along ±X/±Y and yaw-equivalent
strokes. Emit JSON under `docs/contact-snapshots/`. No production change.
Optional live refresh without new screens:

```bash
source scripts/lib/pinocchio_env.sh
export HEXAPOD_PHYSICS_SIM_EXE=/home/volly/pico/hexapod/hexapod-physics-sim/build/hexapod-physics-sim
HEXAPOD_WALK_TEST_CASE=forward_walk HEXAPOD_WALK_CAPACITY_TRACE=1 \
  hexapod-server/build-tests/test_physics_sim_walk_distance --emit-metrics-json
# repeat reverse_walk; optional HEXAPOD_FOOTHOLD_REACH_TRACE=1
```

**B2 — Propose 1–2 tiny middle/front XY candidates** from the map. Score
remaining stroke at plant height and support-polygon / impulse proxies
(`HEXAPOD_FOOT_PHYSICS_TRACE=1`). Prefer opt-in offset near
`kNominalReachFraction` / `computeNominalStance`, not WAVE miss-window stroke
shorten (A31).

**B3 — A19 regression before any placement sticks.** With placement unset and
the five A19 flags set, require ≥37/40 and route completion (prefer identical
foot records). With placement on, require no drop below that floor and no new
mid-route faults. Do not combine placement with new WAVE membership screens in
one trial.

Primary code touch points when implementing: `foot_reachability.*`,
`body_controller.cpp` (`computeNominalStance`, `kNominalReachFraction`),
walk-distance test / capacity metrics; unit tests in `test_foot_reachability.cpp`.

## Questions to resolve, in order

1. **Where is reach consumed?** For each planted foot, measure its signed remaining horizontal travel in the commanded direction at the requested height, before and after the reach projection. Inspect full stance spells and reverse/strafe as well as forward. A high `workspace_limited` fraction does not by itself prove that moving the nominal foot inward improves motion or preserves support geometry. *(Batch B owns the next measurement.)*
2. **When does the scheduled swing actually unload?** Record raw/fused contact, normal impulse, planned phase, foot height above the last planted contact, and actual joint tracking from liftoff through touchdown. Separate early contact, delayed liftoff, recontact, and deliberately held stance. Compare the middle pair with the rear pair. *(Batch F / C after membership design lands.)*
3. **How much motor effort is available at operating speed?** Record for every joint and substep: target/actual angle and speed, PD requested torque, speed-dependent available torque, applied torque, whether the request was clipped, and actuator work. Summarize p50/p95/p99 and the fraction clipped separately for stance and swing. Display both `|τ_applied|/τ_stall` and `|τ_requested|/τ_available(v)|`; neither alone is a hardware margin.
4. **What share is command/governor loss versus mechanical slip?** Keep requested, governed, and actual body speed, completed touchdown span, used planted stroke, contact mismatch, and world-foot slip in the same time window. In the first run, body forward speed was 55% of governed speed, but per-leg slip and phase-dependent loading require a time-aligned explanation.

## Work batches

### A. Measurement and visualiser readiness

- [x] Capture the first paired forward baseline with the rebuilt current test and Pinocchio mode 1. No production setting changed.
- [x] Add directional annulus-reach and phase-binned contact census to the live test; verify against the default forward/reverse/turn cases and a unit test. The new trace is opt-in.
- [x] Add an opt-in, per-joint simulator motor-envelope trace with requested, speed-available, and applied torque, explicit wire indices and units. Validate torque and impulse accounting against the existing motor tests; recovered-retry and physical hardware capacity remain separate.
- [x] Trace swing start, endpoint, body-pose transform, final reach projection, and stance–swing discontinuities. A last-emitted-start-only screen closed the jump but increased swing contact; it was reverted.
- [x] Screen actual-start plus earlier smooth lift; reject because the limiting feet still drag in early swing and turn-in-place reverses yaw. Preserve the first-quarter target/measured clearance analyzer.
- [x] Screen a post-reach, contact-referenced clearance correction. Forward/reverse progress and swing-contact metrics improved, but the translation-only opt-in fails the existing fault-positive long-walk stress gate; no default change.
- [x] Measure actual collision-sphere clearance and per-leg normal impulse, and probe a mid-swing yaw transition. A smooth opt-in yaw blend removed the observed hard switch; long-walk stress remains red.
- [x] Repeat isolated forward/reverse/left/right strafe/left/right diagonal screens five times each and add an exact-sample measured-tilt safety CTest under the long-walk configuration. All short gates pass, but long-walk SpeedLimit/hold flakiness exists with the screen both off and on.
- [x] Measure command-aligned body progress in five matched full-profile compass runs per direction. All six direction medians improve by 11.6–15.4%, without a larger governor-scaled request; 60/60 short cases pass. The user subsequently chose the A11 default switch with the ten-minute soak explicitly unrun.
- [ ] Add an observation panel to the interactive visualiser: planned versus measured contacts and feet, remaining reach by leg, requested/governed/actual speed, target versus measured joint rate, and motor envelope headroom. Mark stale/missing data rather than displaying it as zero. The server owns all estimates and authority decisions.
- [ ] Finish the visualiser command round trip in a local interactive stack. A12 removed the render-thread UDP wait, matches `command_result.ref`, synchronized the command-channel documentation, and passed 11 visualiser tests plus a headless live-server socket check. The remaining gate is actual GUI click/command/apply and authority/gamepad restoration under WSLg, including an unavailable-endpoint responsiveness check.

### B. Recover usable planted stroke — **executed 2026-11-09**

Design detail is under **Design — planted stroke / reach** above. A19 WAVE
freeze is a hard non-regression for every B trial.

- [x] **B1.** Observation-only per-leg, per-direction workspace map at loaded 0.14 m stance height (`foot_reachability` grid/polar). Emit `docs/contact-snapshots/` JSON. Optional forward/reverse `HEXAPOD_WALK_CAPACITY_TRACE` refresh.
- [x] **B2.** Propose 1–2 tiny middle/front nominal XY candidates; score feasible stroke **and** support polygon/contact force. Default-off opt-in only; cadence/stride/height/actuators/solver fixed. Forward/reverse first, then lateral/turn; reject direction trades.
- [x] **B3.** Before any placement sticks: A19 five-flag replay ≥37/40 + route complete with placement unset; with placement on, no drop below that floor. Do not combine with batch F screens in one trial.
- [x] Require less reach clipping, increased measured stance stroke/body progress, and unchanged support/lift/height gates before making a production placement change.

**Batch B result (2026-11-09):** map at
`docs/contact-snapshots/locomotion-reach-map-0p14-20261109.json`. Primary
candidate shipped default-off as `HEXAPOD_NOMINAL_STANCE_SHIFT_SCREEN=1`
(middle medial 8 mm; front medial 5 mm + aft 5 mm). Isolated forward/reverse
walks both improved horizontal progress and roughly doubled middle-pair
remaining reach. A19 with placement **unset** held **37/40** and completed the
route; with placement **on**, the scenario exited mid-WAVE (`exit=1`, clearance
0/1). **Do not promote** the placement screen; leave default-off only.

### C. Restore clean swing transfer — **executed 2026-11-09**

- [x] Finish the causal swing-transfer classification if residual drag warrants another gait change **after** any Batch B recentering. A1/A6 already measured phase-binned contact, actual collision-sphere clearance and normal impulse; remaining work is to distinguish late liftoff, early touchdown, recontact and gait hold on the **current default** across full swing spells, including command-apex tracking.
- [x] Only if that census identifies a persistent issue after any reach recentering, screen one targeted trajectory/phase change against the A11 default. Compare unloaded time and later plant quality; keep contact-debounce grace and safety support checks.

**Batch C result (2026-11-09):** census
`docs/contact-snapshots/locomotion-swing-transfer-census-20261109.json` plus
classifier `scripts/analyze_swing_transfer.py`. On A11 default (B/F unset),
forward/reverse both passed with high complete-spell recontact (limiting pairs
often 100%) and early-swing hold ≈22% on rear/middle or front/middle — warrant
fired. Opt-in `HEXAPOD_SWING_UNLOAD_HOLD_SCREEN=1` keeps stance kinematics until
raw contact clears or swing τ≥0.15. Isolated forward/reverse: both passed, net
horiz ≈+4.5%, held=0; recontact taxonomy not repaired. A19 five-flag + screen:
route complete, clearance **26/41** (below ≥37/40). **Do not promote**; leave
default-off.

### D. Speed and stride sweep

- [ ] Optional *further-capacity* experiment, not a prerequisite for the A11 default: after geometric/contact bottlenecks are measured, sweep stride request alone (+5%, +10%) at fixed cadence and command, then cadence alone at fixed stride. Score achieved speed, used stroke, slip, joint speed, envelope clipping, clearance and support margin; do not combine candidates before standalone gates pass.
- [x] Meet the campaign's ≥10% median useful-progress selection target without sacrificing the named direction and clearance gates. A10 measured +11.6–15.4% across six directions in five matched pairs each; A11 switched that same path on by default. This is not a changed product gate.
- [ ] Finish *post-default* qualification if a release requires the original full gate: A11 passed 18 focused CTests, earlier work passed 100 perturbed 60 s seeds, and frozen 240 Hz physics p99 was 0.820 ms. Full `verify.sh` and the ten-minute feasible-gait soak were **not** run; the user explicitly chose to proceed without the latter. Do not claim a full-campaign pass or hide unrelated legacy-PGS results.

### E. Physical-servo calibration

- [ ] Identify the fitted servo variant and measure voltage under walking load, current, no-load speed and a safe short-duration torque/speed point. Compare these to the manufacturer's listing and the model. Record uncertainty and thermal/current limits. Change the simulator motor constants only in a separately scored plant-model campaign; revalidate all walking results after any such change.

### F. WAVE support-membership redesign — **opt-in implemented 2026-11-09**

Design detail is under **Design — WAVE support-membership redesign** above.
Follows Batch B; never combine with `HEXAPOD_NOMINAL_STANCE_SHIFT_SCREEN` in one trial.

- [x] Research current membership / hold / receiving-support interaction (A15–A34).
- [x] Write layered membership + bounded-wait + score-gate design (this document).
- [x] Implement opt-in layered membership (`load-bearing` / `hold-protected` / `pending-receiver`) in `support_assessment` + stability/feasibility consumers.
- [x] Bound liftoff/early-swing waits for designated pending receivers; keep 14 mm Z cap; no cascade-hold release.
- [x] Pass route-level score gates vs frozen A19 (≥37/40, collection, hold histograms, telemetry) before retaining.
- [x] Update `docs/ALGORITHMS_SERVER_LOCOMOTION.md` §18.3 when predicates land.

**Batch F screen:** `HEXAPOD_WAVE_SUPPORT_MEMBERSHIP_SCREEN=1` (default off).
Locked pair relation: contralateral same-row. Telemetry:
`HEXAPOD_SUPPORT_MEMBERSHIP_TRACE=1`.

**Batch F score gate (2026-11-09, placement unset):** route completes both ways.
A19 baseline **37/40**, reverse WAVE collection 80.51%. Membership on:
**33/38** cleared (below A19 floor), reverse WAVE collection 79.01% (all six
segments still >70%), first physics divergence at step 856, membership-trace
means load-bearing≈4.08 / hold-protected≈0.14 / pending≈0.14 / false-member≈0.05.
Hold counts stayed modest (not A34-class). **Do not retain** as a default; leave
opt-in only until clearance recovers to ≥37/40.

## Experiment record

For each screen append a row here or attach a JSON report under `docs/contact-snapshots/`:

| Date / tree and binary hashes | One changed variable | Cases and repetitions | Progress; used stroke; contact and reach | Torque envelope; speed; energy | Existing gates / decision |
|---|---|---|---|---|---|
| 2026-09-23, `24cf1c0` + visualiser/command dirty tree; hashes in baseline JSON | Simulator torque scale 1.00 versus 0.73 | Isolated forward, one each | 0.08847 versus 0.08830 m/s forward; four legs 80–96% workspace limited; middle-pair swing contact about 48–52% | Peak applied/stall 54.6% versus 72.6%; target cap 7.48 rad/s; no held samples | Both named cases pass. Keep as diagnosis; start batch A. |
| 2026-09-23, same base; hashes in census JSON | No changed plant variable; phase/reach observation | Forward ×3, reverse ×1, turn ×1 | Forward rear pair <0.2 mm mean reach; reverse flips the pair. Middle pair has late liftoff and early recontact, not apex contact. | Exact speed-dependent torque headroom still unmeasured | All five named cases pass, zero held. Keep instrumentation; diagnose touchdown XY/Z coupling. |
| 2026-09-23, temporary screen builds, then reverted | Inward nominal reach 0.50/0.45; separately forward-lean scale 0.75/0.50 | Isolated forward, one run per setting | Inward neutral shift gave ~2–4% forward-speed lift but rear stance reach still depleted; lower lean slowed progress | No torque-envelope conclusion | Reject both as production levers on current evidence. No default change. |
| 2026-09-23, same base; hashes in motor report | Opt-in exact Pinocchio motor trace | Isolated forward, one run; 7,180 healthy substeps | Directional reach remains the measured constraint | Zero clipping over 129,240 healthy-joint samples; maximum group p99 request/available 0.537; 20 recovered substeps excluded | Named walk gate passes. Keep diagnostics; do not raise torque. |
| 2026-09-23, same base; hashes in boundary report | Test-only actual stance endpoint as swing start, then reverted | Forward/reverse one run each, plus 14,400 forward per-leg trace samples per setting | Limiting-pair liftoff jump 57–58→7 mm; forward/reverse body speed +7.4/+6.5%; limiting-pair swing contact rose ~12–14 points | Zero held on the paired runs; no new motor limit | Reject standalone lever; pair continuity with early lift in a separate bounded screen. |
| 2026-09-23, same base; hashes in lift-screen report | Test-only reachable start plus C1 early lift, then reverted | Forward/reverse/turn one run each; paired forward phase and full-rate clearance traces | Forward/reverse body speed +~14/+~13% but rear early contact 21/30→79/79%; early commanded Z lowered ~23 mm | Zero held; early-contact phase never forced to touchdown | Reject: turn yaw +2.80→−3.03 rad and real liftoff clearance worsened. |
| 2026-09-23, same base; hashes in A5 report | Opt-in post-reach contact-referenced clearance, pure planar translation only | Forward/reverse five matched pairs; selected CTests, stand, strafe left/right one pair, long-walk stress | Median speed +11.5/+13.4%; raw planned-swing contact about 31→21%; strafe net displacement improved in one pair | All paired isolated walks had zero held; stress also zero held but avoided the expected fault | Keep opt-in only: 12/12 selected checks pass, but fault-positive long-walk stress fails; mixed-command boundary and physical clearance unqualified. |
| 2026-09-23, same base; hashes in A6 report | Opt-in physical sphere/normal-impulse trace; smooth yaw attenuation replaces exact-zero gate | Forward physical trace one matched pair; explicit yaw transition; sequential and canonical CTests; two safety probes | Middle-pair early/late physical contact fell; mid-swing sphere clearance rose; yaw-boundary target jump 13.1→3.1 mm | Zero held in named checks; both deliberate unsafe cases still TIP_OVER | Keep screen opt-in: fault-positive long-walk still fails without a fault. Do not change default or stress gate. |
| 2026-09-23, same base; hashes in A7 report | No new plant lever; qualify existing clearance screen across directions and separate safety detection | 30 matched off/on directional pairs, 3 off + 3 on long stress, one injected safety pair | Isolated forward/reverse median speed +11.5/+13.2%; strafe/diagonal displacement +14–21%; 60/60 short gates pass | Short cases zero held; long stress intermittent on both modes, including SpeedLimit→BUS_TIMEOUT; injected tilt detected at exact sample without holds | Keep opt-in. Long-run robustness and existing stress gate remain unresolved; do not promote. |
| 2026-09-23, same base; hashes in A8 report | Split fault-positive 0.6 m/s stress input from feasible 60 s health and exact-sample tilt safety | Five matched off/on healthy long walks, old-input trace census, safety CTest each mode | Healthy path medians 2.896/3.022 m; all 10 full walk windows complete | Healthy case 0 held/read failures; old input had swing-femur SpeedLimit hold on two contacts and separate no-hold tilts | Keep screen opt-in; retain old input explicitly for diagnosis, do not tune plant or solver from one hold. |
| 2026-09-23, same base; hashes in A9 report | Live seeded initial pose/contact order; no production lever | 100 matched off/on feasible 60 s pairs, five reversed-order pairs, traced historical stress repeat | 200/200 main passes; median scored path 2.894/3.036 m, all 100 path pairs positive; reversed five also positive | Zero main held/fault/read failures; aggressive repeat had roll/contact-loss before tibia SpeedLimit hold | Keep screen opt-in. Feasible seed gate green; old 0.6 m/s stress is a separate capacity/load-transfer diagnostic. |
| 2026-09-24, `24cf1c0` dirty tree; hashes in A10 report | Diagnostic command-aligned progress metric; existing clearance screen off/on | Five matched pairs in each of six compass headings, alternating run order; frozen v16 timing at 240 Hz | All 30 pairs positive; useful-progress direction medians +11.6–15.4%; planned-swing raw-contact medians lower in all six | 60/60 short passes, zero held; frozen physics-step p99 0.820 ms (<4 ms), not a screened-controller timing result | Selection target met by direction medians. Keep opt-in: user skipped ten-minute endurance soak; no default or gate change. |
| 2026-09-24, same tree; A11 | Make the previously qualified contact-clearance path the unset-environment default; retain exact `=0` opt-out | Eighteen focused default-on CTests; one forward run each unset / `=1` / `=0` | Forward useful progress 0.208 / 0.210 / 0.187 m; all three passed with zero held | 18/18 CTests passed, including stress, tilt-safety, stand, replay, and clearance; ten-minute soak and full verify skipped | Promote correction to default with the endurance evidence gap disclosed; leave solver and safety limits unchanged. |
| 2026-11-09, Batch B | `HEXAPOD_NOMINAL_STANCE_SHIFT_SCREEN` middle/front XY (default off) | Reach map JSON; forward/reverse walk metrics; A19 off/on | Map: front −X travel ~2 mm at Z=−0.14. Walks: horiz +30/+56 mm; middle reach ~2× | A19 unset 37/40 complete; placement on mid-WAVE abort | Keep screen default-off; do not promote. |
| 2026-11-09, Batch F | `HEXAPOD_WAVE_SUPPORT_MEMBERSHIP_SCREEN` layered roles + contralateral pair gate | Unit tests + A19 score gate (placement unset) | Route OK; clearance 33/38 vs A19 37/40; collection all >70% | Trace means LB/HP/PR/FM ≈4.08/0.14/0.14/0.05; 14 mm Z cap unchanged | Keep opt-in only; do not retain (clearance below floor). |
| 2026-11-09, Batch C | Census on A11 default; then `HEXAPOD_SWING_UNLOAD_HOLD_SCREEN` | Fwd/rev capacity+physics traces; isolated off/on; A19 off/on | Census warrant: recontact≥25% and/or early hold≥15% on limiting pairs. Screen: net +~4.5% isolated; A19 26/41 | Zero held on isolated; WAVE mid-contact up | Keep default-off; do not promote (A19 clearance fail). |
| 2026-11-09, WAVE ascent | `HEXAPOD_WAVE_ASCENT_RATE_SCREEN` toe-up slew + early-phase hold | A19 off/on, placement/membership/unload unset | Route complete. Cleared 37/38 vs 37/40. RL and ML left the miss list; FL peak −0.01 mm, load 3.45 N. Mid-contact 153/921 → 92/924 | First physics change step 6007 | Keep default-off. FL miss remains; swing count dropped. |
| 2026-11-09, receiver XY | `HEXAPOD_WAVE_RECEIVER_XY_SCREEN` ≤15 mm toward last contact when 14 mm lower is saturated | A19 with ascent on, then ascent+XY | Route complete. Cleared 36/38 vs ascent-only 37/38. FL peaks 0.45 mm / 0.0 mm, loads 1.31 N and 3.9 N | Mid-contact 92/924 → 115/935 | Do not keep. Default-off. |
| 2026-11-09, receiver squat | `HEXAPOD_WAVE_RECEIVER_SQUAT_SCREEN` shortens contacting feet while a receiver is at the 14 mm cap and the body is above command | A19 five flags, squat off then on | Off 37/40, route complete. On, FL peak 3.89 mm and load 1.31 N, then exit 1. Cleared 36/41 with new loaded swings | Reverse-WAVE peak 0.183 → 0.231 m/s. First physics change step 6091 | Do not keep. Default-off. |
| 2026-11-09, prop squat | Same screen, only the contralateral partner commanded below its last contact | A19 five flags, off then on | Route complete. Original FL 5.18 mm / 1.26 N. Later FL 0.0 mm / 4.16 N. Cleared 34/39 | Reverse peak stayed 0.183 m/s. First physics change step 6939 | Do not keep. Default-off. |
| 2026-11-09, overshoot bleed | `HEXAPOD_WAVE_BODY_OVERSHOOT_SCREEN` lowers effective stance 5 mm/s, cap 20 mm, once native WAVE overshoot exceeds 10 mm | A19 five flags, bleed off then on | Route complete. Cleared 37/39 vs 37/40. FL moved to 36.6 s at −0.11 mm / 4.81 N. RL left the miss list | Reverse peak 0.183 → 0.191 m/s. First physics change step 6003 | Do not keep. Default-off. Stop this track. |
| 2026-11-09, reverse lean sign | `HEXAPOD_WAVE_REVERSE_LEAN_SIGN_SCREEN` negates the vx pitch lean on native WAVE when vx < 0 | A19 five flags, off then on | Route complete. Cleared 32/38. Front-right −0.0 mm / 5.78 N. Height above 140 mm 17.5 → 14.4 mm mean. Measured pitch +0.024 → +0.092 | Reverse peak 0.183 → 0.181 m/s. First physics change step 6003 | Do not keep. Default-off. |
| 2026-11-10, measured lift clock | `HEXAPOD_WAVE_MEASURED_LIFT_CLOCK` halves shared phase while an early-swing foot is under 10 mm, for at most 150 ms | A19 five flags, off then on | Route complete. Cleared 24/27 vs 37/40. Mid-swing gap ~23–26 mm vs 25–42 mm. Middle-right 0.0 mm / 4.53 N | Reverse peak 0.183 → 0.227 m/s. First physics change step 6005 | Do not keep. Default-off. |
| 2026-11-10, early contact phase | `HEXAPOD_WAVE_EARLY_CONTACT_PHASE_SCREEN` ignores ExpectedTouchdown and unconfirmed contact before τ 0.86 | A19 five flags, off then on | Route complete. Cleared 36/41 vs 37/40. Original FL window 7.93 mm / 0.65 N, then FL 0.01 mm / 4.84 N. Middle-right 0.05 mm / 2.78 N | Reverse peak 0.183 → 0.217 m/s. First physics change step 6265 | Do not keep. Default-off. |
| 2026-11-10, joint split | `HEXAPOD_WAVE_JOINT_SPLIT_SCREEN` spends a toe-down femur/tibia step on closing tracking error. No phase hold, no horizontal slow | A19 five flags, off then on | Route complete. Cleared 35/37 vs 37/40. RL and ML left the miss list. FL −0.01 mm / 3.57 N. New rear-right 0.59 mm / 0.05 N | Mid-contact 153/921 → 99/927. Reverse peak 0.183 → 0.184 m/s. First physics change step 6007 | Do not keep. Default-off. |
| 2026-11-10, selective joint split | `HEXAPOD_WAVE_SELECTIVE_JOINT_SPLIT` same refusal only when plant gap exceeds the slew gap | A19 five flags, off then on | Exit 1 after reverse WAVE. Cleared 31/41. RL and ML stayed misses. New loads: middle-right 6.83 N, front-right 6.69 N, later front-left 5.74 N | First physics change step 6015. 7867 physics steps | Do not keep. Default-off. The unissued lift is entirely slew, not IK (IK column 0.0 mm). |
| 2026-11-10, uniform leg slew | `HEXAPOD_WAVE_UNIFORM_LEG_SLEW` scales a swing leg's whole joint step so the foot stays on the IK ray | A19 five flags, off then on | Exit 1 during reverse WAVE. Cleared 16/45. Middle contact 529/864. Many loaded swings, front-left 5.62 N and front-right 5.36 N | First physics change step 6003. 7648 physics steps | Do not keep. Default-off. Clearance line stops. |
| 2026-11-19, swing execution | `HEXAPOD_WAVE_SWING_EXECUTION` leads a WAVE ascent only when the joint-rate path fits the slot, and is back on the schedule at touchdown | A19 five flags only | Route completes. Reverse WAVE 38/42 above 1 mm. Collection 0.827. Leg 5 at 34.965 s is 0.00 mm at 5.68 N with 115 ms of stance kinematics | Peak planar 0.245 m/s. Server exit 0 | Do not keep. 38/42 is below 37/40, and the leg 5 miss is a loaded hold. Default-off. |

### Reproduce the first baseline

From the repository root, after rebuilding `hexapod-server/build-tests/test_physics_sim_walk_distance` and the physics simulator:

```bash
source scripts/lib/pinocchio_env.sh
export HEXAPOD_PHYSICS_SIM_EXE=/home/volly/pico/hexapod/hexapod-physics-sim/build/hexapod-physics-sim
unset HEXAPOD_WALK_TEST_SOLVER_MODE HEXAPOD_SWING_CONTACT_HEIGHT HEXAPOD_WALK_LOAD_PHASE
HEXAPOD_WALK_TEST_CASE=forward_walk HEXAPOD_SERVO_TORQUE_SCALE=1 \
  hexapod-server/build-tests/test_physics_sim_walk_distance --emit-metrics-json
HEXAPOD_WALK_TEST_CASE=forward_walk HEXAPOD_SERVO_TORQUE_SCALE=0.73 \
  hexapod-server/build-tests/test_physics_sim_walk_distance --emit-metrics-json
```

The `0.73` setting is a diagnostic simulator sensitivity check. No gait, protocol, visualiser, servo, or safety default is changed by this document.

For an opt-in full-rate reach/contact/joint trace from the repository root, add `HEXAPOD_WALK_CAPACITY_TRACE=1` to one isolated test invocation above. JSON records named `walk_capacity_trace` go to stderr; `--emit-metrics-json` continues to emit the aggregate census on stdout. This controller-side trace has no motor torque; use the simulator-side trace below for that quantity.

For actual motor effort on one isolated case, from the repository root with rebuilt simulator and server test binaries:

```bash
set -o pipefail
source scripts/lib/pinocchio_env.sh
export HEXAPOD_PHYSICS_SIM_EXE=/home/volly/pico/hexapod/hexapod-physics-sim/build/hexapod-physics-sim
HEXAPOD_WALK_TEST_CASE=forward_walk HEXAPOD_WALK_TEST_CHILD_STDIO=1 \
HEXAPOD_PROXIMAL_TRACE_SERVO_CAPACITY=1 \
  hexapod-server/build-tests/test_physics_sim_walk_distance --emit-metrics-json 2>&1 \
  | python3 scripts/analyze_locomotion_capacity.py
```

The analyzer reads only samples between the test's walk-window markers. It ignores stand warmup and records recovered/held steps as skipped rather than mislabeling them healthy.

For the foothold boundary census, run one isolated forward case with `HEXAPOD_FOOTHOLD_REACH_TRACE=1` and pipe combined output to `python3 scripts/analyze_foothold_reach.py`. The report groups each leg's late swing and stance entry, plus paired target jumps at both phase boundaries. It is a diagnostic on the production settings; the rejected actual-start screen is not left in the tree.

For the physical sphere/load audit, build the simulator and the walk-distance test together, then run one isolated forward case with `HEXAPOD_WALK_TEST_CHILD_STDIO=1 HEXAPOD_FOOT_PHYSICS_TRACE=1 HEXAPOD_FOOTHOLD_REACH_TRACE=1`. Pipe combined output to `python3 scripts/analyze_foot_physics.py`. Repeat with `HEXAPOD_SWING_CONTACT_CLEARANCE_SCREEN=0` and `=1`; do not compare a trace from one binary to a differently built plant. The foot trace is deliberately absent from legacy-only builds.

For the yaw-boundary audit, run `test_locomotion_regression_suite --case clearance_yaw_transition_probe --emit-metrics-json` with `HEXAPOD_LOCOMOTION_CHILD_STDIO=1 HEXAPOD_FOOTHOLD_REACH_TRACE=1` and pipe combined output to `python3 scripts/analyze_contact_screen_transitions.py`. The case is explicit-only so it does not alter canonical or stress profile membership.
