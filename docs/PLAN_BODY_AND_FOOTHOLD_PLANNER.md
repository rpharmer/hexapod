# Body and foothold planner implementation plan

Planning baseline 2026-12-02. Status **specified for simulation**. See the
[locomotion roadmap](LOCOMOTION_ROADMAP.md) for the programme and the
[handoff review](PLAN_WAVE_SWING_EXECUTION.md#locomotion-review-and-implementation-plan-2026-12-02)
for the current ownership defects. **Physical work is deferred.**

## Objective and first scope

Plan one body path, one reachable swing and the support needed to execute
both. The plan starts with measured world anchors and the last issued joint
targets. It carries through measured touchdown and reserves enough reach for
the next exchange. The gait scheduler retains step order and nominates the
next donor. The measured handoff owner determines whether a proposal may
become a committed exchange.

Start with one WAVE donor on a known level plane. Look ahead one additional
departure conditionally. Reuse the existing gait, safety limits, motion
governor, joint-rate fitter, estimator and simulator. The single-donor
version does not schedule a simultaneous TRIPOD group. Validate it at a
WAVE-to-TRIPOD boundary where it can hand a measured stance to the existing
group owner. Group planning and terrain are follow-on implementations.

The motivating failure is a coupled one. The earlier R1 approach needed
286–292 ms including landing grace. The measured-motion forecast gave
80–100 ms while the braking counterfactual gave 340–355 ms. A later trial
achieved 300 ms of measured horizon and verified the shorter R1 return
when ownership survived to touchdown. These replays give the planner two
different cases to distinguish. One has a feasible geometry proposal without
achieved support. The other has measured support but needs execution and
handback to preserve it.

## Interfaces and authority

| Component | Inputs and outputs |
| --- | --- |
| `GaitScheduler` and governor | Supply a proposal identity, donor and possible successor, governed twist and stance height, earliest release, latest confirm-by time, and nominal lift and touchdown. Changes to requested direction, gait or stop generate a new intent identity before slew. |
| `ControlPipeline` | Builds one immutable snapshot from the current measured pose and twist, raw contact/load, enabled-leg and joint-state quality, last issued joints, geometry and existing ownership. Carry control time and sensor acquisition time explicitly. Pair raw and fused evidence by sample identity. Resolve observation, owner decision, executor acknowledgement and output in one tick. |
| Proposed `BodyFootholdPlanner` | Evaluates the snapshot and proposal without changing gait phase, controller memory or targets. Returns a feasible proposal, a constrained preparation option, or a refusal with the binding constraint. Assigns no release authority. |
| `MeasuredHandoffCoordinator` and `WaveStepExecutor` | Reserve the proposal, supervise preparation, validate live release proof, commit the joint trajectory and deliver a single terminal outcome. The owner invalidates uncommitted work on a changed intent and still owns a bounded return for a foot already released. |
| `BodyController` and final output path | Apply the admitted body reference and fixed stance anchors with the existing IK/rate guards. For continuity checks, return the final issued joints and any workspace or rate clipping to the next control snapshot. On loaded landing, carry the achieved world anchor into stance; blend from the last issued target using the existing handback. |
| Replay and telemetry | Report the proposal plus actual booking, actuator output, terminal result and subsequent handback under one request identity. Count proposals, committed releases, refused fits, measured touchdowns and next departures independently. |

Initial files are `hexapod-server/include/control/body_foothold_planner.hpp`,
`hexapod-server/src/control/body_foothold_planner.cpp`, and
`hexapod-server/tests/test_body_foothold_planner.cpp`. Use the existing
server core and CTest targets. The runtime adapters come after the pure
planner. Expose the plan through existing opt-in traces before adding any
user-facing configuration.

### Data contract

- **Measured snapshot.** Include monotonic command time, acquisition time,
  sample ID, pose source and validity, estimator or frame epoch, measured
  body pose and twist, measured and last issued joints with source and age,
  and raw and fused contact evidence kept distinct. A valid stance anchor
  points to the measured touchdown that established it. Keep that world
  position until a deliberate re-anchor with fresh proof. Record toe slip
  against it instead of moving the anchor with measured FK.
- **Request.** Include an intent generation and gait proposal identity,
  scheduling window, donor, next nominated donor if known, nominal body
  and foot references, and the existing geometry and control limits.
  Capture the world frame once. Store returns and footholds in world
  coordinates. Project to body only at the corresponding pose sample.
- **Proposal.** Include the source sample, command and frame identities,
  donor and receiving set, fixed world anchors, body pose and twist
  samples, ground reference and touchdown target, fitted joint trajectory,
  earliest release, arrival estimate, and absolute confirmation deadline.
  Carry minimum reach, support and rate reserves and the limiting
  leg/time. Carry expected following support as conditional evidence.
- **Decision.** Return feasible, prepare/wait or refuse. Explain invalid
  evidence, unknown ground, missing supported geometry, reach, rate,
  clearance, insufficient time or exhausted evaluation budget as
  distinguishable outcomes. A failed fit cannot produce an executable
  target or silently extend the booked time.

Use the current monotonic control clock for interval arithmetic. Convert
measurement times using the existing clock mapping. A duplicate, stale
or out-of-order sample supplies no new proof. An epoch change invalidates
uncommitted proposals even when the leg and command bits still match.

### Geometry, evidence and time

Reuse `SupportExchangePose` for transforms, `assessSupportState` and
`supportPolygonClearanceExcludingLeg` for support geometry, and the existing
reach annulus, leg IK and joint dynamics limits. Reuse the twist-integrated
foothold helpers from `foothold_planner.hpp`, the rate-fit API in
`rate_feasible_swing.hpp` and the one-following-step feasibility work in
`support_exchange_preview`. Audit the equivalents before extracting common
helpers. Keep projected COM and foot points in the same gravity-horizontal
frame for a polygon test.

A forecast is conditional on the tested anchors and path. A planned
receiver, contact switch assertion or nonzero interval impulse supplies
only its own kind of evidence. Use the existing live support admission
rules for the simulated receiving set. Track endpoint contact, interval
load and substep continuity separately. A potential future receiver
enters the next-step forecast conditionally. Only observed support enters
present release proof.

Use one absolute confirmation deadline. The effective end is the minimum
of the request deadline, the support horizon and any already-active
executor deadline. Reserve preparation/settlement and landing proof time
before passing a remaining motion budget to the fitter. Convert durations
to control ticks conservatively. Include release, expected arrival and
the deadline in path samples. Use the existing bounded landing policy.
A replan consumes remaining motion time and reserved proof time within
the same deadline. The scorer checks actual loaded touchdown against that
deadline.

## Deterministic bounded search

1. **Validate once.** Check that measured pose, all required joint states,
   observations and the issued command identity are usable. Build the
   current release-excluded support mask from measured evidence. Reuse
   fixed observed anchors from the stance owner and the known floor
   height. Require a known landing patch at the candidate XY. An empty
   or stale patch has a refusal outcome.
2. **Generate body paths in a fixed order.** Use continuation from the
   measured twist toward the governed command, a rate-bounded slowdown,
   and a settled hold. The slow-down and hold paths begin from the
   measured pose and twist and fit within the current response bounds.
   Use the same body path to transform each candidate touchdown and
   every fixed receiver. Include yaw, height and tilt effects from the
   current controller policy. Use achieved deceleration to re-evaluate
   release. The planned deceleration supplies a preparation request.
3. **Enumerate supporting triangles.** Exclude the donor and any
   disabled or unqualified foot. Prefer a booked set while its proof
   remains valid. If no set is booked, enumerate feasible measured
   triangles in stable mask order. Preserve the higher-level support
   guard if it needs more evidence than the minimum triangle.
4. **Generate a small foothold set.** Start with the existing nominal
   endpoint expressed at the candidate arrival pose. Consider shortening
   projected travel and shifting the endpoint inside the existing
   reach budget. Include a fore-aft and a lateral alternative and
   deduplicate equivalent points. Use existing bounds and geometry.
   Screen the descent and candidate footprint using the same world
   reference. The first version has three body paths, at most five
   touchdown candidates per path, and at most ten support triangles
   from the five non-donor feet.
5. **Screen cheaply, then fit.** Sample stance anchors against the
   body path through the loaded landing window. Check support inset,
   reach, available time and ground feasibility. Carry signed reserves
   and the first violation. Start offline with the existing 20 ms
   support forecast grid plus event boundaries. Recheck finalists at
   the 5 ms control cadence. Run full `fitRateFeasibleSwing` and joint
   trajectory/clearance checks for at most six finalists, with one
   per feasible moving path before filling remaining slots in score
   order. Verify that the fitted arrival still matches the checked
   body path. Recheck the endpoint and remaining horizon if the
   fitter changes arrival. Check actual command continuity from the
   last issued joints. Predicted clearance remains a forecast.
6. **Rank only feasible candidates.** Prefer useful command-aligned
   motion among candidates with enough reserve to complete the first
   exchange and a viable conditional next exchange. Compare the
   weakest support/reach/time reserves and minimize unnecessary
   foothold or body displacement as tie-breaks. Give a prepared hold
   or brake its own outcome when the moving candidates cannot fit.
   Use stable candidate ordering for exact ties. A second-step
   lookahead carries the first landing anchor and body state forward,
   calls the existing following-step check, and reports continuation
   feasibility without scheduling the second donor.
7. **Admit and monitor.** Book a proposal only through the owner and
   recheck the measured triangle, donor unloading, achieved pose/twist
   and remaining fit before committing. Keep the anchors and deadline
   through flight. If the planned path loses reach or support, retain
   the current owner and inhibit other departures. Use the existing
   bounded measured-ground descent if feasible and its ground reference
   is valid. Carry a terminal recovery result if the return cannot be
   certified. Hard fault handling has priority. Confirm actual clearance,
   contact and load before transferring the stance and enabling the
   following departure.

The stated candidate counts are initial implementation bounds for shadow
measurement. Generate on proposal or material pre-release evidence change.
Revalidate the committed plan each control tick. Measure work per candidate,
worst-case invocations and wall-time separately from the simulation clock.
If the measured budget is excessive, reduce the search or move proposal
generation off the critical tick with age and identity checks. Reuse the
last still-valid plan only under its original bounds. The per-tick safety
and evidence checks remain on the control thread.

## Implementation batches

| Batch | Deliverable | Exit evidence |
| --- | --- | --- |
| 1. Snapshot and reference cases | Build the pure planner data contract and a replay adapter. Convert the existing R1 short-horizon target, a positive supported return, and the passing diagonal reference to ID-labelled input fixtures. Preserve their contact and timestamp semantics. | Known failed and feasible cases check the expected binding constraint. Restoring from a fixture reproduces its relevant input evidence. Frame and command identities survive replay. |
| 2. Body paths and foothold search | Implement the bounded generation, reach/support screens, ranking and fit. Add conditional following-step feasibility and return trace. Connect the fitter and basic ground/stance references through existing helpers. | A stationary or slowed path correctly keeps release waiting when achieved motion gives insufficient horizon. A feasible positive candidate carries an admissible next stance. Synthetic cases cover a short deadline, limited joint motion, unknown terrain and a dead-end next step. |
| 3. Simulation shadow | Feed snapshots at proposal events on the reviewed branch. Compare nominal, braked and measured outcomes. Score deterministic evaluation caps, observed false confidence, stalls, candidate choice and timing. | Full-route physics digests match with the shadow on and off. The failure and positive cases both exercise the planner. Measured support gaps and limiting legs are visible. End-to-end timing fits the existing integration budget or has a documented remedy. |
| 4. One live WAVE exchange | After the WAVE ownership/replan fixes pass, publish the selected body and foothold references through the measured owner. Add atomic commit acknowledgement and one shared deadline. Keep the mode simulation-only and off by default. | One measured exchange completes release, clearance, loaded landing and following stance. The target recovery commits within its deadline, with no second release during recovery. The exact unaffected comparison remains intact. |
| 5. Repeated and interrupted exchanges | Apply the same contract to consecutive WAVE releases and an explicit WAVE-to-TRIPOD handback. Begin with the existing receiving group and normal stance policy. Treat stop, reversal, missing evidence and hard fault as distinct events. | Both consecutive exchanges pass observed support and reach checks. Exposed stop and reversal recover within their respective bounds or reach a documented terminal hold. Fresh restart proof and independent fault priority pass. |
| 6. Broader admission | Use the existing qualification recipes for nearby timings, mixed routes and directions. Once single-donor behaviour is repeatable, propose a group request with donor masks, joint plans per donor and a shared receiving set/budget. Qualify RIPPLE and TRIPOD adapters separately. Add terrain candidates after simulated patch confidence and obstacle clearance tests. | Existing clearance, progress, penetration, joint limit, timing and held-state gates pass for each enabled scope. Demonstrate a repeatable improvement in the named support-limited failures over the current owner alone. Retain disabled/reference configurations for reproduction and rollback. |

Start batches 1 and 2 independently of active control changes. Batch 3
can run while the same-tick ownership, stale feedback, terminal outcome
and restart fixes are being completed. Batch 4 depends on those fixes and
the shadow results. Use short deterministic fixtures for development and a
small named live matrix for each admission decision.

### Batch 1–2 host slice (2026-12-02)

Pure planner files `body_foothold_planner.hpp` / `.cpp` and
`test_body_foothold_planner` land the data contract, three ID-labelled
fixtures (R1 short-horizon, positive supported return, diagonal reference)
and a deterministic bounded search with conditional next-foothold screening.
No live owner wiring and no default-on flags.

Reach/support helpers are wired into the optional geometry cheap screen:
`footInReachAnnulus` / annulus margin, `supportPolygonClearanceExcludingLeg`,
`forecastWaveSupport`, and `forecastFollowingWaveSupport`, with
`alignFixtureToGeometry` placing anchors on `computeNominalStance`. A host
shadow unit compares numeric vs geometry decisions on the three fixtures.

### Batch 3 simulation shadow (opt-in, default off)

`HEXAPOD_NATIVE_BODY_FOOTHOLD_SHADOW=1` / qualify `--body-foothold-shadow`
(requires `--wave-support-exchange`) runs observation-only
`evaluateShadow` at WAVE exchange proposal events and book
`Transfer::Started` (`event=proposal|book`). It emits
`body_foothold_shadow` JSON and must not gate release or change physics
digests. Geometry finalists run `fitRateFeasibleSwing` (at most six) and
record `used_rate_fit` / fitted arrival/duration. Short-route digest
screen: one diagonal + one stop before full BATCH5.

### Batch 4 WAVE booking observations (opt-in, default off)

`HEXAPOD_NATIVE_BODY_FOOTHOLD_LIVE=1` / qualify `--body-foothold-live`
(requires `--measured-handoff`) evaluates the planner when WAVE books a
step and records the proposal on the measured owner's request. The owner
still uses the existing support proof, deadline and commit acknowledgement.
The planner emits `body_foothold_live` JSON for observation. Landings and
body targets continue through the existing exchange commands.

### Batch 5 repeated and interrupted screens (2026-12-02)

The agent's unpaced `BATCH5_ROUTE_MATRIX` reports eight passing routes
with identical physics digests between the planner-off and planner-on
runs. The feasible booking experiment logged a retarget at 46.727 s on
the repeated diagonal. The executor committed a newly fitted swing
90 ms later. The retarget was local to the booking tick, and the
release path did not read the stored proposal. The scores verify
noninterference. Actuation remains parked in the integration candidate.

For the next live admission, carry one booked proposal identity from
booking to commit, revalidate and fit it from the actual issued state
within the original deadline, then log the swing and body references
accepted by the executor. The test needs a feasible, meaningfully
different target whose issued trajectory demonstrably changes.
Original artifacts are under
`/var/tmp/hexapod-batch6-foothold-{off,live}-20261202a`.

### Host WAVE alternate foothold coverage (2026-12-03)

Host fixture `testHostWaveAlternateFootholdCoverage` (component/regression
only; opt-in live path defaults off) places the exchange seed outside the
planning annulus so `evaluate()` selects a reachable ±15 mm neighbor. It
traces booking → retarget helpers → executor commit → issued joints with
injected contact/load samples. It does **not** exercise the full server
controller release path or physics-measured touchdown — that remains the
live placement gate (see controller foothold handover). Keep
`wave-tripod-repeated-diagonal` 294/294 as the noninterference reference.

### Controller live WAVE foothold path (2026-12-03)

Release observability: `body_foothold_retarget` follows one `planner_sample_id`
across book → release pose → requested/accepted XY shift → slot/owner/exchange
deadlines → precise status, distinct from the fresh planner diagnostic.

The 2026-12-03 comparison used these opt-in qualify flags.
`--body-foothold-clamp-apply` walks a booked alternate back to ≤20 mm with
`settle_before_end` retarget timing; `--body-foothold-force-refuse` overshoots
the cap.

Measured on `wave-tripod-repeated-diagonal` (gate still open):
- **Clamp-apply:** travel-biased planar 10.5 mm apply verifies loaded
  touchdown (`settle_before_end` restores ascent budget) but full route is
  **294/300** with later clearance misses — live placement gate **open**.
  Pure lateral clamps toward the booked point land then tilt.
- **Force-refuse:** `shift_cap`, 294/294, reference digest.
- **Reference off + live (no clamp):** both 294/294, digest
  `9d30c3aebc1ba6a810706a04c1dd8a642d99901f3951790f61bc06ede0b7078b`.

### Separate placement from flight timing and support transfer (2026-12-04)

The phase-only following diagnostic predicts leg 4 at 272 ms, with
zero support for both the alternate and the passing reference. The
actual repeated diagonal retarget run tried to book leg 2 later in WAVE,
then entered TRIPOD with a different receiving group. A tentative phase
ordering is diagnostic until the release controller can ground it in
the selected receiving feet and their evidence.

The archived off, timing-only and placement-only runs start from the
same release tick, owner deadline and initial support. Keep the
50 ms reference confirmation window and the two fresh loaded samples.

| Replay | Manipulated input | Result |
| --- | --- | --- |
| Reference | Original landing, 165 ms swing and 50 ms confirmation | 294/294, verified loaded handback at the deadline |
| Timing only | Original landing, 155 ms swing and 60 ms confirmation | Lands 10 ms earlier. The later exchange stalls and the estimator stops the route. |
| Placement only | 10.5 mm alternate, original swing profile timing and confirmation | Two raw loaded samples by the deadline. The fused contact signal misses the first, and the executor times out. |
| Matched contact and load | 10.5 mm alternate, original schedule and native contact/impulse evidence | The alternate verifies loaded at the same 46.025 s handback as the reference. The later leg 2 exchange misses lift. The route stops at 48.520 s, with 231/234 swings clear. |
| Matched evidence plus stance transfer | Carry measured alternate XY into stance | Passes the first WAVE to TRIPOD transition. The next transition stops at 55.440 s, with 264/269 swings clear. |

The timing-only result rejects shortening the flight to buy more
confirmation time on this route. The retarget now changes the endpoint
only when the new descent fits the original profile. Release search
reserves the same 50 ms for contact confirmation. After clearance
proof and arrival, an alternate may use contact and normal impulse from
the same valid simulator sample, as existing reserved WAVE steps do.
It still needs two consecutive loaded samples by the original deadline.

The two matched-evidence experiments lowered the following-exchange
screen for diagnosis. A separate run with raw evidence confined to
landing reproduced the matched-contact physics digest and the same
46.025 s loaded handback. Keep the guard on for qualification. Both
experiments stopped with invalid height and velocity observations
after a later TRIPOD entry. The stance transfer reduced the immediate
disruption and remains an experiment. At the second transition, leg 0's
travel preview required 675 ms at entry and 1.123 s just before release,
against 218–224 ms of swing. The floor is a rate-feasibility estimate.
It identifies where to check the available support and reach before the
estimator stops. The route gate is still open.

The guarded build passed all six focused CTests. The three runs below
used the same server and simulator on the repeated-diagonal scenario.

| Mode | Swings cleared | Alternate disposition |
| --- | ---: | --- |
| Planner off | 294/294 | Reference |
| Forced refusal | 294/294 | `shift_cap`, original touchdown |
| Clamp enabled | 294/294 | `following_unproven`, original touchdown and `live_alternate_commit_missing` |

All three produced the reference physics digest
`9d30c3aebc1ba6a810706a04c1dd8a642d99901f3951790f61bc06ede0b7078b`.
The clamp run is a qualification failure because it exercised the
fallback. Keep the live changes on the review branch.

The next control change should bind a successor to the actual release
decision. Use the received touchdown to refresh measured anchors and
body motion. Once the gait offers a concrete donor or departing
group, evaluate the common support and timing of the remaining feet.
Record the planned and actually loaded support masks, issued-to-measured
joint error, and support expiry at both the departure and the transition.
Reuse the known-donor checks in `fitFollowingWaveStep` when the next
owner is WAVE. Keep the existing group authority for TRIPOD. Score
the next actual release and the remaining route from the same live
alternate before considering promotion.

Artifacts are under
`/var/tmp/hexapod-foothold-continuation.bI28At`. The runner and traces include
`replay.sh`, `final-{off,refuse,clamp}` and `final-landing-only`.
The unchanged reference is in `/var/tmp/hexapod-release-review-59cd1fe.2NVncm/off`.

### Measured receiver anchors and terminal ownership (2026-12-04)

The first following WAVE booking after the alternate is leg 4. It
expires before the next failure reported by the estimator. In the
46.170 s booking, the L3/R2/L1 receiver set stays physically in place.
At the planned release, measured drift since booking is 0.16–0.26 mm.
The old check sees 34.55 mm for L3 because the recorded reference is
the preceding issued target and the distance is taken on XZ. The
server's world frame is Z-up. Its horizontal distance is on XY.
The new book uses measured FK for observed plants and retains the
issued goal for provisional receivers. Release still needs fresh load,
margin and reach proof. The same 20 mm limit now measures horizontal
drift. The unit test distinguishes horizontal Y motion from height.

The next booked WAVE swing for leg 2 exposed an independent authority
defect. Fifteen milliseconds into its 315 ms slot, the coordinator
reported Landed based on two loaded samples at the starting plant.
The executor stayed active and eventually reported MissedLift. Landing
and failure now return ownership through the executor's terminal
result. The terminal is delivered even when a gait change or recovery
disables normal WAVE departure.

Two test-local comparisons started from the previously verified
10.5 mm alternate. They temporarily permitted the alternate past the
speculative following screen.

| Comparison | Outcome |
| --- | --- |
| Sampled leg 2 trajectory, same owner window | Forecast 6.44 mm of mid-flight clearance. Physics peaked at 0.41 mm and the executor reported MissedLift. The route stopped at 48.325 s. |
| Carry measured XY into stance and reuse the loaded TRIPOD release rebase | Full route completed and every progress segment passed, with minimum progress 73.1%. Clearance was 295/300. A later WAVE return missed lift and the WAVE exchange gates remained red. |

The sampled path and loaded-release rebase remain experimental.
Reference and forced refusal on the measured-anchor change alone
reproduce 294/294 with the original digest. The guarded clamp still
reports a missing alternate commit and keeps the original plant.

This batch's traces and anchor reconstruction are under
`/var/tmp/hexapod-foothold-following.uloS0B`.

### Follow-on load transfer and recovery identity (2026-12-04)

Reference and forced refusal with the measured anchors and terminal
ownership changes reproduce 294/294 and the reference physics digest.
In a separate replay that permits exactly one alternate, the ownership
fix completes the full route. Clearance is 294/297, and the missed
WAVE lift and exchange remain unqualified. Leg 2's terminal now reaches
the owner even though it coincides with the transition to TRIPOD.

The current draft with the phase-guessed successor removed does commit
and verify the first alternate. It clears 234/234 scored swings before
the 49.375 s estimator stop. The route and progress gates still fail.
Leg 4 is in ordinary TRIPOD swing at the stop and still carries
2.36 N. Its issued target is about 84 mm from the measured foot in XY.
This is a further case of the loaded release seam documented in the
[WAVE execution campaign](PLAN_WAVE_SWING_EXECUTION.md#loaded-tripod-swing-continuity-after-wave).

A separate bounded load-transfer trial after the original alternate
takes leg 4 from a 3.69 N booking to a verified release at 0.58 N.
The existing correction, reach and release limits remain in force.
The same receiver set has fresh load at release. Ten milliseconds
later L3 carries 1.85 N over the sample interval with the endpoint
contact flag off. At 15 ms its normal load is zero. The owner requests
a return, the lift never clears, and the route still stops early.
Unload relief therefore opens the release window. Stable support
through the start of flight is the remaining physical prerequisite.

This replay also exposed a recordkeeping error. A bounded return
resets the active trajectory clock. The terminal trace used that
clock to identify an earlier release, leaving the actual commit
unpaired. The executor now retains the commit time separately from
its trajectory start. The terminal trace and owned-foot samples
refer to the original commit. The regression test verifies the
clock change, commit identity and terminal disposition. Qualification
still checks the actual outcome and unchanged support and deadline
bounds.

A reserved-flight comparison preobserved backup feet. At 46.270 s,
the executor confirmed the R3/R2/L1 backup and the coordinator
asked for Return based on the expired L3/R2/L1 triangle in the
original booking. The backup allocator now owns per-sample support
for the committed reservation. The coordinator still controls release,
the time and command envelope, and terminal handback. Use the
allocator's decision only for the same observation and within the
original tilt bound.

The corrected replay accepted the backup at 46.270 s without issuing
a conflicting return. At 46.275 s, R3 lost load. The original triangle
had recovered for one sample and needed another to certify transfer.
The executor correctly ended the flight with SupportLost and the
replay still failed qualification. This is a physical reserve gap
after the corrected handoff. Starting standby preparation one load
response earlier and extending a weak stance foot with the existing
2 mm standby correction did not solve it. It unloaded the primary
triangle before leg 4 could release and moved the later loss to leg 2.
The release needs a support budget that covers both the current group
and a viable replacement during the transfer.

The guarded build passes all six focused CTests. Its reference and
forced-refusal replays each clear 294/294 with the exact reference
digest. The guarded clamp clears the same baseline and reports
missing alternate coverage. The backup trial and the early weak-plant
preparation stay separate from the guarded implementation.

In the unloading replay the original release was at 46.255 s, the
replan at 46.270 s and the terminal at 46.415 s. The updated trace
links the terminal to 46.255 s and reproduces the exact physics
digest and failed outcome.

The controlled replay artifacts are under
`/var/tmp/hexapod-followon-load.QBfI9U`.

### Receiver load and body motion during the leg 4 transfer (2026-12-04)

Full-start simulation reproduced the exact 294/294 reference and the
original backup-transfer failure. The failing state and its next 720
substep requests were captured separately. Restoring the standalone
cutpoint reached the same starting configuration and velocity, but
27 of the next 34 endpoint contact masks differed from the live run.
Peak position divergence in that window was 0.865 mm. Use the
full-start simulation for contact-response comparisons.

At follow-on booking (46.170 s), L3, R2 and L1 carried 4.51, 2.86
and 3.58 N. R3 was the standby, about 0.21 mm off the plane with
zero measured normal load. At leg 4 release (46.255 s), R3 carried
only 0.64 N. L3 reached zero at 46.270 s, when the backup took over.
R3 dropped to 0.07 N at 46.275 s. The projected chassis stayed
about 35 mm inside the backup triangle at the swap. The missing
reserve was in load continuity.

The measured-foot geometry gives a static vertical balance check.
Adding 1 N at R3 while preserving total vertical force and roll/pitch
moments calls for roughly −0.735 N at L3, −0.707 N at R2 and +0.442 N
at L1. The headroom above 1 N on each primary was 2.63 N at booking.
A proportional decrease across all primary feet changes the moment.
The load preview logs the predicted reserve and measured standby load
in the existing trace. It uses the current simulated observation
and gives no contact or release authority.

| Bounded full-start trial | Leg 4 result |
| --- | --- |
| Original follow-on unload and reserve | Support lost 20 ms after release |
| Proportional load redistribution | Support lost after 25 ms |
| 50% XY restraint toward the booked issued anchors | Support lost after 60 ms |
| Proportional redistribution and XY restraint | Release missed |
| Static force-and-moment redistribution | Release missed |
| Static force-and-moment redistribution and XY restraint | Release missed |

All trials preserve the first alternate's measured loaded touchdown.
None verifies a second owned exchange or finishes the route qualified.
The static balance is a load-space prediction. Issuing target offsets
with the same coefficients assumes a joint and contact response that
the live plant does not provide. The trials therefore remain in the
simulation scratch tree. The repeated-diagonal 294/294 reference,
forced refusal, clearance, support and deadline checks remain in force.

Fixed ±1 mm preparation pulses isolated the first response to the
standby command. Each pulse ramps over 20 ms, holds 30 ms, and fades
over 20 ms. The first changed physics sample arrived 15 ms after
booking. The table compares the 11 samples from 20 to 70 ms after
booking against the same unmodified failing prefix.

| Pulse | Mean R3 load change | Minimum primary load | Samples with all four feet observed above 1 N | Leg 4 result |
| --- | ---: | ---: | ---: | --- |
| Extend R3 | +0.09 N | 1.19 N | 7/11 | Release missed |
| Retract R3 | −0.66 N | 2.89 N | 2/11 | Support lost after 50 ms |
| Balanced extension | +0.22 N | 2.29 N | 9/11 | Supported through 120 ms, missed lift |
| Balanced retraction | −0.93 N | 3.42 N | 1/11 | Support lost after 5 ms |

The balanced pulse's success in carrying support through the slot
exposes a separate lift problem. In the 50% XY-restraint replay,
40 ms after release the issued toe was 6.5 mm above the floor.
The measured toe was still on the floor, with 0.26 rad of tibia error
and 0.12 rad of femur error. The free-joint forecast had predicted
3.9 mm of clearance within the slot. A moving-pose shadow forecast
also accepted the fit, predicting 2.2 mm of clearance and 115 ms
to arrival. Neither forecast models the donor's remaining load.

Full XY restraint of the primary alone kept leg 4 supported for a
shorter 105 ms slot and still missed lift. Full restraint of all four
prepared feet deferred leg 4 and produced a different second loaded
touchdown, L1 at 54.010 s. That replay stops at 56.440 s after the
body reaches the existing native velocity limit and scores 273/275.
This establishes a second measured exchange on that variant while
leaving the named leg 4 exchange and the end-to-end gates open.

The lift-first sampled fit declined the balanced-pulse release.
With 50% XY restraint, the sampled command could commit after the
trial recomputed its remaining ascent time from its own arrival.
It reached 0.55 mm and lost support after 55 ms. The original
support and owner deadlines remained in force. Separate 2 mm
and 4 mm early apex corrections with the balanced pulse lost
support after 85 and 40 ms, respectively, without clearing.
The balanced-pulse control peaked at 0.19 mm in its original
deadline. Keeping the foot lower can protect support while the
donor still contributes, so an extension can trade one failure
for the other.

The next planner experiment should budget an independently loaded
receiver set and a short vertical departure from the measured
donor pose as one preparation problem. Predict the resulting
normal-load response over the first actuator response interval,
including the donor's current joint error and the measured body
motion. Keep the donor's horizontal departure tied to observed
lift. Compare against the full-start 120 ms support control before
using it in the repeated-diagonal route. Both the named leg 4
touchdown and the full route still need to clear qualification.

The new trace reports R3 headroom of 2.64 N from the booked FK points
and 0 N current load at 46.170 s. The unit regression checks force
and moment preservation, receiver order, degeneracy and underload.
The six focused CTests pass. The guarded reference and forced refusal
both clear 294/294 and keep the same physics digest
`9d30c3aebc1ba6a810706a04c1dd8a642d99901f3951790f61bc06ede0b7078b`.
The guarded clamp reports only missing alternate coverage and keeps
the same score and digest.

The native captures, counterfactual builds and machine-readable pulse
comparison are under `/var/tmp/hexapod-support-transfer.WD7wTQ`.

### World-anchored departure trial (2026-12-04)

The fitted WAVE executor can now reserve a separate world-vertical
lift and hold the donor toe's world XY through the clearance check.
The command continues horizontally only with two fresh clear samples
at the end of that stage. If clearance is missing, the foot returns at
the same XY. Both paths are checked for reach and directional joint
rate through the original swing and touchdown-confirmation window.
The original coordinator still owns release, and the executor retains
its live support and touchdown checks. Preparation brings the donor's
issued XY toward its measured plant while retaining the command height.

Use `--wave-vertical-departure` with `--wave-support-exchange`,
`--measured-handoff`, `--wave-stance-reservation`, `--wave-support-backup`
and `--wave-ascent-wait` for simulation qualification. The stage is
opt-in. The existing backup load trend now reports the weakest
projected receiver, whether a backup has load evidence, and the donor's
XY separation and joint tracking error at the same observation.
The force forecast extrapolates the measured load trend and does not
estimate the full contact response after the donor moves.

The comparison that enabled the experiment only after the first loaded
alternate kept that touchdown at 46.025 s. At 46.250 s the leg 4 donor
was 0.8 mm from the issued XY with a largest joint tracking error of
0.06 rad, down from about 15 mm and 0.20 rad in the unmodified replay.
The full 34 mm horizontal stroke could not fit after the new lift stage.

A scratch half-stroke of approximately 17 mm made the fit pass at
46.250 s. The next sample went from 0.90 N to 1.20 N on the donor, so
the two-sample release proof failed. With the balanced pulse, the fit
passed at 46.250 s and 46.260 s. The intervening sample loaded the
donor to 2.77 N. Raw solver status was healthy on those samples.
Increasing the eligible booking lead by one actuator time constant
left the booking time and physics traces identical in all three
comparisons. The short foothold and earlier-booking variants remain
scratch experiments.

The integrated opt-in comparison applied the stage to the first
owned WAVE step. That step was rate-feasible and lost support 15 ms
after release. The follow-on leg 4 case and repeated-diagonal route
still fail qualification. The next decision is how to sustain the
unload through both release samples and verify receiver reserve during
the vertical departure. Merely shortening the fitted path leaves that
load problem open.

A separate trial held the already-issued world height near release, so
chassis descent could not put the donor back under load by lowering its
target. It still skipped leg 4. L1 then closed a second measured WAVE
exchange at 47.420 s with 3.41 mm peak clearance. The route stopped at
54.530 s at the existing velocity boundary and scored 259/264. A repeat
reproduced the same physics digest and both verified touchdowns. The
height hold stays in the scratch variant. It shows that the staged
executor can complete a measured lift and landing when the preparation
provides a workable release.

Six focused CTests pass, including the launch fit, the two-sample
clearance gate, the vertical return, and rejection of a large issued-to-
measured gap. The final off and forced-refusal runs each score 294/294
with the exact reference physics digest. The final guarded clamp
reports only missing alternate coverage with that same digest.

The captures and scratch variants are under
`/var/tmp/hexapod-staged-departure.SmhH0J`.

### Sustained unload and stance height recovery (2026-12-04)

The unsuccessful leg 4 booking can run out of actuator time before
its absolute deadline. At that boundary the unloading term stopped
while the donor continued in stance kinematics. The issued height
target went from about 3 mm above the measured ground reference to
12 mm below in one 5 ms sample. The simulation-only
`--wave-stance-handback` comparison fades out that vertical
correction from the last issued target over one existing preparation
response interval. It keeps the nominal stance XY, leaves the release
and deadline logic in place, and resets on clock reversal or loss
of the ordinary WAVE stance context.

In the continuous preparation trial, leg 4 met both release samples
and committed at 46.255 s. The primary support failed 75 ms later.
The old L3/R2/L1 triangle had lost L3 and the R3 backup had dropped
out. R2/L2/L1 still carried load, but its raw ground-plane margin
was about 5.8 mm even before the required inset. This was a real gap
in qualified support. The toe's physical clearance stayed below
0.07 mm in that window despite an issued apex nearly 8 mm above the
ground reference.

A bounded load-feedback preparation started from the observed floor
and obtained the same leg 4 release. A trapezoidal world path used
the same joint-rate limit and booked slot and fit about 26 mm of
horizontal travel. The support lasted the full 120 ms. The foot
still cleared only 0.15 mm and the owner returned a missed lift.
A separate feedback variant completed the full route at 292/297
but skipped leg 4 and still missed the clearance and exchange gates.

| Flight change from the trapezoidal control | Leg 4 outcome | Peak measured clearance |
| --- | --- | ---: |
| Original stance commands | Missed lift at 120 ms | 0.15 mm |
| Chassis-height correction capped at 2 mm | Support lost at 50 ms | 0.12 mm |
| Chassis-height correction capped at 4 mm | Missed lift at 125 ms | 0.73 mm |
| Hold the primary's issued world XY | Qualification failed | 0.41 mm |
| Hold the primary's issued world XYZ | Qualification failed | 0.11 mm |

The matched height comparison reproduced the trapezoidal control
digest. The larger height correction helped the toe leave the plane
without reaching the existing 2 mm requirement. Adding a rigid
receiver hold left the same trade-off. These control changes remain
scratch experiments.

The final 80 ms vertical handback reduced the first drop from
15.1 mm to 0.22 mm and completed the route at 292/296. It exactly
reproduced the earlier 80 ms trial digest. The matched handback-off
comparison reproduced the archived 259/264 run and its two verified
touchdowns. With handback on, the later L1 step reported landed but
scored 1.968 mm of physical clearance. At that peak the estimated
toe was 2.307 mm above its recorded ground reference. The independent
loaded-touchdown qualification failed and only the first touchdown
verified. The 40 ms handback ended earlier with a different miss.
The handback remains a separate simulation opt-in.

Six focused tests pass, including recovery from the captured height
discontinuity and reset on clock reversal. The reference and forced
refusal each preserve the exact 294/294 physics digest. The integrated
vertical-departure comparison with handback enabled still loses
support on the first owned WAVE step, exactly as the archived
vertical-departure comparison.

The next planner decision needs to choose a support group and a
longer usable vertical departure before booking. The current
experiment can prove unload and sustain its existing slot, but
the donor is still on the floor when horizontal travel would need
to begin. Re-evaluate a shorter foothold or a different donor with
a measured loaded-rise forecast and reserve time for the following
exchange. Keep the physical clearance and loaded touchdown proofs
as the acceptance criterion.

Full-start captures and source overlays are under
`/var/tmp/hexapod-wave-load-plateau.wnh1Bs`.

### Plan the body and support transition before booking

The scheduler proposes a leg order and cadence. The body and foothold
planner chooses when to transfer support, which feet will carry it,
how the body will move, and where the departing foot will land.
The measured handoff coordinator owns release and the absolute deadline.
The executor owns the contact and clearance decisions during the booked
step. The first migration covers one WAVE exchange and checks the next
exchange before accepting the landing.

The motivating precedents cover different parts of the design. HAntR
uses world-frame foot targets and changes body pose around them.
Walknet and HECTOR use neighbouring legs' phase and load information
to influence liftoff. MIT Cheetah 3 uses predicted support capability
to coordinate leg transitions and contact events to adjust execution.
HyQ demonstrates joint planning of body motion, contact sequence and
footholds with actuation constraints. Our position-commanded servos
need their own measured loaded-lift response.

- [HAntR locomotion control](https://comrob.fel.cvut.cz/papers/access21hantr.pdf#page=8)
- [Walknet](https://link.springer.com/article/10.1007/s00422-013-0563-5) and
  [HECTOR](https://journals.plos.org/plosone/article?id=10.1371%2Fjournal.pone.0230620)
- [Cheetah 3 adaptive leg transitions](https://dspace.mit.edu/entities/publication/5f2d4832-cd48-4ff9-8ea3-111739e93033)
  and [contact-event execution](https://dspace.mit.edu/entities/publication/5a481bf8-fa1a-48c6-8525-52c7d50e0ec7)
- [HyQ contact, gait and body motion planning](https://arxiv.org/abs/1904.04595)

The migration begins with a planner-owned timing budget evaluated in
shadow before the existing booking. It accounts for preparation,
physical clearance, remaining swing travel and descent, touchdown
confirmation, and following support. Measured contact is required
for support authority. A geometry forecast or a rate-fit command does
not supply a measured loaded-rise bound. A trial that ends without
clearance records how long that particular command and starting
condition were observed. That observation can rule out a shorter
budget for the same trajectory.

Next, build bounded loaded-rise estimates from supported departure
trials at representative poses and body velocities. Check the
estimates on held-out cases, including the clearance discrepancy
seen on L1. Feed candidate-specific response estimates into the
pre-book planner. A braking candidate must account for the measured
body motion while it slows. A shorter landing or a different donor
must pass its own reach, speed, support and following-exchange checks.

Only after the shadow planner explains the failed slot and proposes
a replacement with positive time and support reserve should it
publish a simulation booking. The executor still has to verify the
replacement's physical clearance and loaded touchdown. A usable
result must also complete the repeated-diagonal route and preserve
the exact reference and forced-refusal results.

The first implementation emits `wave_booking_shadow` under the
existing `--body-foothold-shadow` flag. It screens the prospective
WAVE booking against the current receiver sample, time for a bounded
rise, descent and landing confirmation, and the next support forecast.
It reports the braked geometry horizon separately because that path
needs its own motion fit and load-response evidence. Live proposals
without a matched loaded-rise estimate remain conditional.

The replay scorer records the first two-sample physical clearance,
or the elapsed observation without clearance when a supported step
ends with a missed lift. It withholds that latter observation on
support loss or a gap in the physics samples. Observations are joined
to the issued candidate by donor and commit time. They are diagnostic
data for the response model, with no runtime authority. A legacy swing
can move laterally before achieving clearance, so the commit trace
only assigns a sequential measured-lift budget to a staged swing.

The archived staged leg 4 miss used a 170 ms reservation, with
65 ms for travel and descent and 50 ms for touchdown proof. The
remaining clearance budget was 55 ms. The full 120 ms motion ended
without two clear samples. The separate L1 success confirmed clearance
125 ms after release and closed a verified loaded touchdown. These
are observations of different motions. A later planner must fit
or bound a replacement in its own operating conditions.

Six focused CTests pass. The reference, shadow and forced-refusal
routes each clear 294/294 and reproduce the reference physics digest.
The instrumented staged leg 4 failure also reproduces its original
physics digest and pairs the 55 ms clearance budget with the 120 ms
observation on the same commit. The captures and extracted L1
observation are under `/var/tmp/hexapod-prebook-planner.1hSxdG`.

### Fit the continuation and brake as separate paths

The next slice emits `wave_path_candidate` for proposals and
release screens with a fresh measured receiver set. It tests two
body forecasts from the same pose and at the same proposed world
landing. If a path cannot fit that landing, it tries one shorter
landing toward the measured toe within the existing 20 mm shift cap.
The brake forecast decays the measured linear and angular velocity
with the existing load-response time constant. Both forecasts rebase
the donor through preparation, refit the swing against their own
release pose, and check rate and reach on both the departure and the
vertical return. The following support forecast uses the same body
path and begins after touchdown proof. The existing owner deadline
still bounds the release screen.

The brake is a model for screening alternatives in shadow. Measured
response will be needed to use it for booking. A census of 28 distinct
repeated-diagonal physics traces yielded 24 owned follow-on attempts
between 46.025 and 48.000 s. Only L1 had a verified loaded landing
in this interval. The leg 4 failures and the L1 success cannot
calibrate a bound for a different donor or release path.

At the leg 4 miss (46.255 s), both paths retained the receiver
triangle for the full 175 ms screen. The requested 34.4 mm world
stroke failed the motion fit on both paths. Shortening the stroke by
20 mm fit a 120 ms swing on each path. It left 55 ms for clearance,
the same allowance as the staged miss. Removing lateral travel
entirely in the diagnostic probe left the same nominal clearance
allowance. Shortening solves the motion-fit deficit in this snapshot.
Physical lift within the slot still needs evidence.

At 46.500 s in the same replay, the leg 3 brake forecast fit a
360 ms swing with 140 ms for clearance and the required 80 ms of
following support. Continuing motion gave 90 ms for clearance and
zero following support. The next controlled simulation trial should
request the body brake while the receiver set is still supporting
the robot, then compare the measured body motion with the forecast.
At release, use the measured donor and receiver state to refit the
flight under the same deadline. Record clearance, loaded touchdown,
and continuity into the next exchange before trying route-wide use.
A repeat of the leg 4 slot with a shorter stroke would lack that
extra clearance time.

The six focused CTests passed. Reference, shadow and forced refusal
each passed 294/294 swings with identical physics traces. The staged
leg 4 failure also reproduced its archived physics digest and
existing incomplete-route verdict. The replay outputs for this
batch are under `/var/tmp/hexapod-wave-candidate.ICCYcS`.

### Leg 3 supported rebase trial

The controlled simulation trial starts one 5 ms tick after the leg 3
booking at 46.415 s. The reference and trials use the same replay prefix,
receiver set, gait command and original booking deadline. The trial uses
scratch simulation builds for live command changes.

| Change during the booked exchange | Planar speed after 80 ms | Leg 3 outcome |
| --- | ---: | --- |
| None | 84 mm/s | Missed lift, clearance unconfirmed through 205 ms |
| Zero planar and yaw twist at the body interface | 104 mm/s | Booking expired before release |
| Issue receiver targets for the brake pose using the last issued toe anchors | 113 mm/s | Lost support 155 ms after release |
| Combine the brake pose with the zero twist request | 143 mm/s | Lost support 40 ms after release |
| Move the receiver targets toward the measured plants over the existing 80 ms preparation interval | 92 mm/s | Verified clearance in 95 ms and loaded landing before the deadline |

The initial speed was 15 mm/s, and the exponential brake forecast
predicted 6 mm/s at 80 ms. The trials do not validate that decay model.
Changing only the body twist left the stance path in charge. The
pose-only trial preserved the previous command anchors, which required
up to 19.5 mm of reach correction as the body moved away from its
reference. Gradually reducing the receiver command offset cut the peak
reach correction to 0.4 mm. The positive replacement retained the
ordinary twist request and gravity-axis stance target while applying
the horizontal rebase and body pose reference to the receiving feet.

In the positive run, leg 3 released at 46.500 s. The staged swing
had a 140 ms clearance cutoff. Two raw clearance samples confirmed
departure after 95 ms, with a peak clearance of 6.4 mm. The executor
closed the supported landing at 46.860 s, inside the 46.910 s
return deadline. Leg 2 booked with 14.6 mm of margin on the next tick.
That exchange did not complete. The route still failed its
locomotion gates. This is one supported replacement landing on a
particular trial path, so its measured rise time belongs to that path.

The shadow planner now reports the receiving servo fit separately
from the measured support geometry. From the last issued joints, it
checks a horizontal rebase to the measured plants at the command
cadence, preserving the initial issued world height for this
kinematic screen. It then follows the same candidate body path
through touchdown proof. It reports the first receiver blocked by
reach or joint rate and the amount of rebase implied by the snapshot.
The real trial retained the live vertical stance command. Load and
body-path tracking still need separate observations.

The archived brake candidate at 46.500 s retained 415 ms of measured
support geometry but failed its receiver rate fit on leg 1 on the
first tick. The measured and issued receiver toes were separated by
up to 22.6 mm horizontally. The corresponding initial-pose joint
travel would take 52 ms with 5 ms left in the proposed release
preparation. At booking, the same diagnostic was 148 ms with 85 ms
allowed. Receiver preparation therefore needs to be planned earlier
or carried over explicitly into the supported swing. Do not budget a
fresh one-tick rebase when starting from an already active stance
trajectory.

The next sim trial should keep the receiver path continuous across
preparation, release and handback. Fit the remainder from the
actual issued joints, monitor the held receiver loads and track the
next donor through its own loaded landing. Compare that pair of
completed exchanges and the original route progress before considering
live use. Source overlays, the raw replay traces and the machine
readable audits are under `/var/tmp/hexapod-wave-brake-trial.Yupd13`.

### Carry a staged exchange into the next gait

The next controlled replay preserved the successful leg 3 physics
through its loaded landing at 46.860 s. At handback the controller
carried the issued receiver path into the next booking. Leg 1 kept its
anchor and the newly reserved legs 3 and 4 started from their last
issued targets. After this change leg 2 released at 47.105 s with the
existing receiver and donor-load checks. No flight was authorized
before the release gate.

The first leg 2 trial cleared briefly, then regrounded. At the 130 ms
staged cutoff it had 0.69 mm of clearance. A rate-feasible earlier
ascent reached the same commanded apex in 70 ms instead of 120 ms.
That raised the measured clearance at the cutoff to 1.85 mm. The fit
then reserved another 20 ms for clearance and checked the shorter
descent, including the vertical fallback, inside the original slot.
Leg 2 achieved two consecutive 2 mm samples by 145 ms and still had
clearance at the 150 ms cutoff. The 335 ms flight slot and the 50 ms
touchdown allowance were unchanged.

The first attempt with sustained clearance still ended in support
loss after the 47.345 s WAVE-to-TRIPOD command. The transfer kept the
executor alive while clearing WAVE preparation state, so the
coordinator missed that command change. Continuing the receiver
commands alone was insufficient.

The staged return now receives the gait interruption under its
existing owner. With current simulator feedback and observed
reserved support, the coordinator requests the same bounded vertical
return it uses for an in-gait interruption. The fit starts from the
issued joints, retains the original return deadline and reserves two
samples at the command cadence for touchdown. The staged flight
proof stays with the original commit across the replan.

The local trial fit a 42 ms vertical descent with 145 ms remaining at
the gait change. The executor verified leg 2's loaded landing at
47.395 s, 95 ms before the owner deadline. The same run verified leg
3's earlier landing. The full trial scored 291/296 swings and
collected 39.5% of the commanded progress in the affected WAVE
interval. It also reported an unapproved leg 0 departure during
that interval and a later unverified TRIPOD return. Receiver command
carryover and ascent timing remain controlled simulation experiments.

The replay scorer reads the staged cutoff from the commit and
requires two clear physics samples at that boundary. It records
earlier clearance separately so a brief rise followed by regrounding
cannot qualify the step. The reference routes retain the existing
requirements. The six focused CTests and the 294/294 reference,
shadow and forced-refusal replays passed with identical reference
physics. The trial overlays and raw logs are under
`/var/tmp/hexapod-wave-exchange-chain.Xe7mLf`.

The next trial should establish the post-landing TRIPOD release from
the measured incoming support, using the existing command progress
and clearance gates. Move the successful receiver path out of the
fixed replay window only after it remains continuous through that
next transfer.

### Pass the staged landing to the TRIPOD exchange

The return executor verified leg 2 at 47.395 s. The first TRIPOD
exchange still logged no anchor because it had been suspended while
the WAVE swing was owned and had not observed that departure itself.
The pipeline now passes the completed staged leg directly to the
TRIPOD exchange. Staged identity survives a bounded return replan,
and the exchange checks the latest raw contact, measured joint
quality and normal load before using the touchdown as its anchor.
The release checks still apply to its receiver leg.

The receipt restored leg 2 as the anchor and selected leg 3 as its
receiver at 47.465 s. It preserved the complete physics trace in
the controlled replay. At handback leg 4 was already partway
through a scheduled swing, physically loaded at 1.94 N, with its
first TRIPOD target 51 mm horizontally from its last issued position.
That inherited departure never cleared.

A separate trial retained that foot until it returned to scheduled
stance. This preserved both verified WAVE landings, avoided the
partial foot command and led to a verified measured TRIPOD landing
on leg 1. A later leg 0 return timed out. The trial scored 290/298
swings against 291/296 with the touchdown receipt alone, and TRIPOD
progress dropped from 91.6% to 75.9%. Keep the inherited-phase hold
in the simulation experiment.

The separate receipt-only leg 0 booking at 48.550 s had receivers
1, 2 and 5 and no ready sample before its 250 ms preparation
deadline. The donor stayed above the 1 N release limit. A diagnostic
unloading trial let the target rise past the old 2 mm command cap
while the donor was still in contact below the clearance threshold
and the receivers could support it. The request reached 11.75 mm
with 1.10 N still on the donor before expiry. The trial scored
289/296 swings, so the larger correction stays diagnostic.

The remaining planner work is to select a full-slot TRIPOD entry from
measured support and budget receiver preparation and donor unloading
before the stance boundary. The two successful WAVE landings and one
measured TRIPOD landing establish the local sequence. Qualification
still requires the same sequence on a passing route with the existing
swing clearance and travel gates. The seven focused tests passed.
Reference, shadow and forced-refusal runs each passed 294/294 swings
with identical physics. The comparison and raw traces are under
`/var/tmp/hexapod-tripod-entry.cnW7ZQ`.

### Measured TRIPOD entry and support continuity

The entry preview uses the latest measured foot contacts and normal loads.
It checks the gravity-plane support margin for the two scheduled tripods.
When both qualify it prefers the tripod containing the staged touchdown.
It then identifies the least-loaded eligible donor outside that tripod,
holds the identity of the foot that just landed out of the donor search,
and reports the receiving tripod's geometric support horizon. The preview
has no release authority. Flight traces add separate counts for the booked
triangle, eligible alternates, and samples without an eligible triangle.

The controlled replays shared the first 9,480 physics samples through the
second verified WAVE landing at 47.395 s.

| Entry experiment | Result | Decision |
| --- | --- | --- |
| Reseed the scheduler while all feet are on the floor | Settled TRIPOD has 50% duty and a half-cycle offset between its tripods, so there is no all-stance phase. The phase search made no change and the trace matched the touchdown-receipt run. | Reject the phase-only entry. |
| Reserve the measured tripod and release its three donors together | Receivers 0, 3 and 4 were loaded at handback. Donors 1, 2 and 5 were unloaded by 47.495 s and passed the geometric and joint-rate fit checks. No donor made a verified landing. The chassis reached about 0.254 m/s and the scenario aborted at 47.695 s after invalid completed-state evidence. | Reject simultaneous release from the transition pose. |
| Reserve the same tripod and release its least-loaded donor first | Donor 1 had 0.795 N at preview. It cleared by 11.24 mm and verified a loaded landing 455 ms after release. A later booking of the same donor missed lift. The route scored 265/275 swings and 74.6% progress in the affected TRIPOD segment. The receipt-only run scored 291/296 and 91.6%. | Keep the serialized entry as a diagnostic trial. |

The first serialized return lost the booked receivers' measured load on
38 samples, with a longest gap of 170 ms. Across the 91 observations
after launch through touchdown, 53 passed the booked triangle check, 31
had only an alternate, and seven had no eligible triangle. The longest
continuous gap with no eligible triangle was 10 ms. The alternates were
sets 2/3/4 and 2/3/5. The second booking had no alternate and lost every
eligible triangle for up to 75 ms. The replay reports this evidence
separately from verifying unload, clearance and loaded touchdown.

Extend the transition reservation across touchdown and replan the next
donor from the measured state. Before permitting a departure, check the
receiver set through the planned return, including the body's motion and
the time to settle load. A backup can take ownership only while both
sets have enough measured support for the transfer. If neither set
qualifies before departure, keep the donor planted and restore support.
During a return, loss of both sets should trigger the bounded landing
path. The first new screen should repeat the same handback and show
which receiving set owns each interval, then verify that the next
departure advances the exchange and preserves route clearance and
progress.

Trial traces and the audited matched prefix are under
`/var/tmp/hexapod-tripod-full-slot.LOMz3W`. The replay result field
`receiver_geometry_continuity` records sample coverage and leaves the
existing qualification verdict in place.

### Retained TRIPOD reception and phase adoption

The first serialized takeoff lost its endpoint support triangle after
30 ms. The feet in question still received solver impulse across the
completed interval. The replay now records interval and endpoint
triangles separately. It also counts where the booked and the same
backup triangle both pass on two adjacent observations. This census
does not authorize an ownership switch. The first return had 49 such
overlap samples, three endpoint gaps with an interval triangle, and
four observations with neither kind of evidence. The second
ground-referenced return had seven endpoint gaps with an interval
triangle and zero with neither kind. The existing clearance and
touchdown verdicts still apply.

| Trial | Result |
| --- | --- |
| Keep the exchange through the first touchdown and pick the next donor | Leg 2 replaced the repeated leg 1 departure. It cleared 0.77 mm on the body-relative return. The booked support triangle passed at 94 of 99 observations. |
| Also anchor the other stance feet | The first return still landed. Leg 2 cleared 0.56 mm and missed lift as its issued world height fell during the nominally level apex. The run completed 292/304 swings and 70.0% TRIPOD progress. |
| Re-express the follow-on swing from its launch frame in the current measured chassis frame | With the original first return preserved, leg 2 cleared 2.52 mm and verified loaded touchdown. The trial limited each corrected request by directional joint rate. The version with extra stance anchors often could not reach the corrected target and is rejected. |
| Attempt to unload the last foot of the original outgoing tripod | Feet 1, 2 and 5 were the only loaded tripod. Removing leg 5 left no eligible triangle. Retaining all the contact anchors while waiting still aborted. |
| Adopt the loaded complementary tripod | Four consecutive samples confirmed feet 1, 2 and 5 at handback. The scheduler accepted the phase receipt. The same control tick still booked leg 1 using the outgoing schedule, and the route subsequently aborted with an invalid completed state. |
| Use the receipt tick only for handback | The paired replay matched through sample 9,709. Suppressing that stale-schedule booking kept both verified returns and finished all 12,700 samples. It scored 290/296 swings, with 68.5% progress in the affected TRIPOD segment. |

The next candidate should treat touchdown receipt and departure booking
as separate planner decisions. Keep the confirmed complementary tripod
through phase adoption. Then use a fresh gait sample and measured
support forecast to authorize the next full slot. A foot already
carrying the new stance need not swing merely to complete a list of
outgoing feet. The two remaining clearance misses within the affected
segment were on legs 0 and 5. Resolve those under the new ownership
contract before qualifying the entry. The earlier WAVE progress and
touchdown misses also remain open on the experimental route.

The matched trials and diagnostic replay outputs are under
`/var/tmp/hexapod-tripod-continuity.N9SMvb`. Changes to scheduling and world-frame swing
correction remain simulation experiments.

### Isolate phase adoption and qualify the next departure

A confirmed measured group touchdown now gets one stance-only sample.
The exchange publishes the loaded group receipt during prepare, the
scheduler can adopt it, and resolve skips the old schedule for that
sample. The focused test presents a competing swing request on the
receipt sample. It verifies the receipt and checks that all feet stay
in stance without an active return or new plant target. Linking the
test against the old exchange reproduces the extra plant target.
The falling-height route cleared 255/255 swings with a physics trace
identical to the pre-change run. Stop-in-flight cleared 249/249 with
interruption evidence. Reference, shadow and forced refusal each cleared
294/294 with their prior physics digest.

The repeated-diagonal experiment matched through sample 9,709, the
phase receipt. In the fresh sample the scheduled receiving mask was
38, with feet 1, 2 and 5 carrying load. Foot 3 was already 10.6 mm above
the ground. Its contact had disappeared late in the previous return
while it was still commanded in stance. The fresh booking therefore
refused the complete outgoing triangle. The pending-slot experiment
retained the last measured contact anchors and held the next departure.
Foot 3 never regained contact in that preparation window and the route
aborted after invalid completed-state evidence. Keeping the future
outgoing feet anchored earlier in leg 2's return still left foot 3
airborne and aborted the route.

The recorded leg 3 anchor was 18.10 mm in the estimator frame, and the
first blended command was 30.90 mm. The workspace projection passed
that point unchanged. Switching to height-first workspace projection
left the foot's requests the same. A directional-rate projection
toward the full anchor issued a first target of 31.72 mm and also
failed to make the next group eligible. The full anchor consumes
horizontal as well as vertical joint travel. A rate-bounded vertical
descent at the current foot XY reduced early drift and finished all
12,700 samples. The pending group still expired without a release.
The route cleared 290/299 swings and reached 64.9% TRIPOD progress.
The phase-only control cleared 290/296 and reached 68.5%. A paired
descent started as soon as foot 3 had two fresh unloaded contact
misses, before it lifted appreciably. It still did not restore
contact by the next departure, and the route aborted.

Use the following support set when planning the preceding return.
Test whether the body can hold the necessary ground anchors within
the directional joint-rate limits through the return and through
the first new departure. If the set becomes infeasible, defer that
departure while there is still a support set to carry the body.

The transition experiments and paired replays are under `/var/tmp/hexapod-tripod-fresh-receipt.G8BuOi`.
The stance-only receipt guard is retained. The repeated-diagonal
transition still needs a verified departure after phase adoption.

### Forecast stance travel and load before the handoff

Measured TRIPOD release traces now forecast each grounded foot over
the return and load-settling interval. The forecast reports the time
to align the issued joints with the measured anchor separately from
the joint rates required to keep it there. It samples the same anchor
under constant measured twist and braking, checks reachable inverse
kinematics at the command cadence, and records the signed joint changes
at the worst rate. Non-receiving feet also get a static load reserve
estimate from the selected receiving triangle. These measurements
have no release authority.

| At release | Repeated-diagonal, leg 2 return | Falling-height control |
| --- | --- | --- |
| Fixed-anchor reach under braking | All five available feet through 655 ms | All available feet through each forecast window |
| Peak directional rate under braking | 19.1% on the future departing foot 3, 22.5% on receiving foot 5 | At most 33.7% across the single and grouped releases |
| Foot 3 at release and later | 2.67 N at release, 0.87 N at 195 ms, 0.20 N at 395 ms. The physical gap first exceeded 2 mm at 505 ms. | The required grouped return landed and the route cleared 255/255 swings. |

The constant-twist forecast for the repeated-diagonal return makes
large discontinuous knee solutions. Foot 3 changes femur and tibia
by +3.35 and -4.57 rad respectively in one 5 ms interval at 495 ms.
Foot 5 shows the same pattern at 265 ms. This is consistent with
the stateless knee selection switching branches as the extrapolated
chassis passes the anchor. The raw peak rate is unsuitable as a
release gate. Neither extrapolation supplied evidence for the
actual loss of contact.

A separate trial reserved load on foot 3 before leg 2's release and
reduced the requested load on the three selected receivers by its
static wrench contribution. It raised measured load at 195 ms from
0.87 to 2.77 N and delayed the 2 mm gap by 25 ms. The foot still
lost contact as the returning leg loaded, and no next group booked.
Both measured returns landed, but the route stopped after 233/237
cleared swings. Static load allocation early in flight does not cover
the contact and body motion changes at touchdown.

Evaluate the support transfer at touchdown as part of the preceding
return fit. Compare candidate ground landings and body trajectories
while all needed supports are still available. Score the load reserve
through the change in contact set and verify anchor reach and joint
rates on a continuous IK path. Keep the contact-qualified WAVE
transition if the proposed TRIPOD transfer cannot retain enough
support. The current diagnostic traces are under `/var/tmp/hexapod-tripod-contact-forecast.LpMgQ1` and
`/mnt/d/hexapod-wsl-recovery/tripod-contact-forecast.PcdWNZ`.

### Contact-driven WAVE continuation screen

The experiment keeps the effective gait in WAVE when the next
request calls for TRIPOD after a native WAVE interval. It starts by
braking planar and yaw demand, preserving the outgoing body-height
request, and retaining issued stance while an already-owned return
finishes. Fresh, paired simulator contacts and normal impulses must
show the same stable triangle on two consecutive samples. Restart
also requires planted feet and settled body motion. The gait then
reopens from stance at half the incoming command for this simulation
screen.

Enable the experiment with `--contact-wave-fallback` and `--wave-support-exchange` on
the qualification runner. The scorer records effective WAVE separately
from requested TRIPOD. It counts braking, new departures during
braking, verified loaded WAVE landings and command progress. The WAVE
continuation gate uses the full interval, the 70% progress requirement
against the bounded fallback demand and the existing clearance threshold.
The original command progress score and the requested TRIPOD verdict
remain in the report.

| Replay | Observation |
| --- | --- |
| Keep WAVE at the incoming demand | The matched experimental route lost valid completed-state evidence at 47.840 s. |
| Keep WAVE with half demand and keep the outgoing height | The same class of loss occurred at 48.205 s. Scaling alone did not establish a reliable handoff. |
| Brake on contact evidence before resuming WAVE | The native repeated-diagonal replay completed all 12,700 samples with no runtime error. The challenged segment made 16.2% of requested progress and verified no loaded WAVE landing. |
| Reopen from observed stance after braking | The archived pair shared 9,471 physics samples through the handling of the new request. The control stopped at 49.380 s. The fallback completed the challenged interval, with 22.6% requested progress, 3/5 scored swings clearing and zero verified loaded WAVE landings. The next WAVE interval stopped at 54.030 s. |
| Retained fallback, native route | The challenged segment reached 17.5% requested progress, 2/7 cleared swings and zero verified loaded WAVE landings. The run later stopped with a dispatch or result error at 55.000 s. This reproduced on a second run. |

The repeated loss of continuation authority creates short brake and
resume cycles. Reopening the gait each time prevents regular WAVE
execution. A short-gap trial kept the current schedule if support
recovered within one servo response period. It stopped earlier on the
native route, at 40.710 s, after invalid completed-state evidence.
Reject that resume rule.

The existing fallback remains experimental. To close this transition,
give one measured fallback swing ownership of its release, flight and
loaded landing. Keep the body command inside the support budget for
that interval and show a second verified step before testing the full
route again. The artifacts are in `/mnt/d/hexapod-wsl-recovery/tripod-contact-switch.NeXMF8`.

## Acceptance and experiment decisions

- Unit and replay cases cover yaw/tilt frame transforms, stale and
  repeated evidence, moved anchors, a dynamically lost receiver, landed
  versus provisional support, clearance at intermediate samples, rate
  clipping, deadline rounding, deterministic ties and search caps.
- Test an actual positive release and return in the full control pipeline.
  Reject a pass where the new path never executes. Score the unaffected
  comparison separately. Preserve the stop case that interrupted three
  returns at 57.802 s, or a deterministic case reproducing its mechanism.
- Record the original request and the governed motion, issued and observed
  body and toe paths, support continuity, confirmation provenance, step
  delay, progress, slip and controller cost. Check the existing route
  progress threshold in its existing scope. Do not count a denied
  departure as successful travel.
- Retain the planner in shadow if it predicts good support while measured
  reserves fail, if it buys coverage by freezing useful travel, or if the
  same improvement is available from the current owner with a simpler
  change. Prioritize physics or observation work if measured actuation or
  ground evidence remains the limiting input. Consider a larger solver
  only after the bounded search has a reproducible failure with useful
  observations and physical headroom.

## Later-stage handoff

Start with the current branch, worktree and replay configuration. Read the
[WAVE ownership review](PLAN_WAVE_SWING_EXECUTION.md#locomotion-review-and-implementation-plan-2026-12-02)
and confirm which fixes have landed. Reproduce one case that exercises the
remaining failure and one passing reference on the same build. Use the
[handoff qualification runner](../scripts/qualify_gait_handoffs.py) for live
comparisons. Planner fixtures, shadow measurements and the scenario catalogue
can progress while live ownership fixes are in flight.

1. **Prove one live WAVE return, then chain exchanges.** Require the measured
   owner to commit the return and prove loaded support within the original
   deadline. Then show two consecutive loaded handbacks and exercise stop and
   reversal with a leg actually airborne. During recovery, block competing
   departures and check that a restart needs fresh support evidence. Score
   unchanged reference routes separately from routes that exercise the fix.
2. **Extend the contract to RIPPLE and TRIPOD.** Start with RIPPLE and qualify
   its overlapping swings and gait transitions. Develop TRIPOD group planning
   separately, using the existing receiving-group executor. Check every donor
   against the same support plan and deadline before committing the group.
   After release, track each landing independently and preserve hard-fault
   priority through partial landing, stop and restart.
3. **Establish a level-floor simulation envelope.** Test forward, reverse,
   strafe, turns, mixed commands and neighboring transition timings on the
   same plant and estimator. Start with short reproductions and run the
   broader suite for admission. Record the supported command ranges and
   reference configuration. Require existing support, clearance, progress,
   timing and safety gates before broadening the enabled scope.
4. **Increase useful travel within that envelope.** Compare requested,
   governed, issued and achieved motion to locate lost progress. Use joint
   rate and torque headroom, slip, clearance and support wait time to choose
   between stride length, cadence and gait selection. Compare each change
   with the admitted profile on identical scenarios. Revisit the bounded
   search only if a reproducible failure remains with reliable observations
   and mechanical headroom.
5. **Add terrain and navigation in simulation.** Start with observation-only
   terrain estimates on known ground, then exercise slopes, edges, obstacles
   and stale or unknown patches. Have navigation request feasible motion and
   receive achieved progress or a hold reason. Preserve the floor envelope
   and keep measured release authority with the gait executor.

For each batch, leave the next agent the revision, flags, scenario or fixture,
evidence that the path ran, score against the reference, and the first
remaining blocker. Keep live changes opt-in until the enclosing scope passes.
The [broader roadmap](LOCOMOTION_ROADMAP.md) covers follow-on qualification.

**Physical work is deferred.** Keep rail-off checks, on-robot sensor work,
bench trials and powered floor trials parked until separately authorized.
Simulation and host-side mocked preparation can proceed.

### Serialized WAVE lifts under measured support

The first `39.000 s` WAVE-to-TRIPOD request in the repeated-diagonal route
is the lead-in for this probe. Brake translation and yaw, and hold stance
while the last outgoing flight drains. Keep the body-motion feedback from
reintroducing differential travel in the hold. Before authorizing lift, require
two consecutive samples with a planted, unloaded donor and the same
gravity-plane support triangle. The measured residual motion at each sample
must fit within the 8 mm support margin over the existing owner window.

Seed the vertical trajectory from the last issued target and return to the
measured ground point. A reachable path provides joint rate feasibility.
Actual clearance and two loaded samples decide touchdown. Limit the probe to
two different legs, with no overlap. Keep the body braked between them and
stop further departures when the first ownership attempt fails. The
`serial_wave_lifts` evidence in the report checks raw release load, clearance,
exclusive ownership and landing load independently of the runtime verdict.

| Step in the investigation | Result |
| --- | --- |
| Braked command and direct WAVE executor | The fit initially tried to move from issued yaw/XY to measured XY within one command tick. With the issued seed, leg 4 cleared 9.1 mm and returned at 0.86–0.87 N. Body-motion feedback had still commanded translation and yaw during the brake, and the chassis moved 16.2 mm. |
| Hold the feedback and wait for residual motion to settle | In the selected lift, measured drift fell to 0.11 mm before support ended. The load switched from triangle mask 26 to 38. Mask 26 met the measured support rules again at the next changeover, but the immediately previous sample did not contain it. |
| Retain entry-qualified backups within the owned stance | Use a currently loaded, viable backup when it was qualified by both release samples. A sample gap clears that prior qualification. Two support substitutions carried the lift to 5.7 mm. Support then failed with both weak alternatives around 0.94–0.95 N, just below the 1 N gate. Planar drift through that attempt was 0.39 mm. |
| Add bounded normal-load feedback | A weak receiver still had 1.44 N of measured interval load when its endpoint contact bit dropped. The other viable triangle had lost load, so the active swing stopped after 205 ms. |
| Bridge a single supported interval with a grounded backup | Check the previous grounded sample, live interval impulse, margin and less than or equal to 1 mm of receiver height change. The first step of the sequence cleared 5.8 mm and finished with 2.42–2.51 N. The second cleared 2.02 mm and reloaded to 5.23–5.31 N. Its first verified flight came 265 ms after release, after the horizontal cutoff. The executor had no flight proof for touchdown despite the physical return. |
| Separate actual flight from permission to move sideways | Both legs finished inside their 500 ms windows. Late clearance qualified the vertical return without unlocking a horizontal transfer. No competing departures were recorded. |

| Leg index | Peak clearance | Final two normal-load samples | Chassis drift |
| --- | ---: | ---: | ---: |
| 0 | 5.79 mm | 2.42 / 2.51 N | 0.63 mm |
| 2 | 2.02 mm | 5.23 / 5.31 N | 2.03 mm |

The 45-second probe completed all 9,000 steps with no runtime errors.
The experiment passes the two-lift screen. The broader route score stays
open because the probe intentionally holds body progress. The second lift
had only 0.02 mm of clearance reserve over the 2 mm flight gate. Evaluate
that reserve and add a small measured foothold displacement before allowing
body travel through the fallback. Continue to qualify the original route
separately.

Simulation artifacts for these trials are in
`/mnt/d/hexapod-wsl-recovery/tripod-owned-step.pv7g8V`. The default-off
repeated-diagonal control passed 294/294 swings over 12,700 steps with the
same physics digest as the previous campaign control.


#### Clearance reserve and the release sample

The same second lift tracked its issued foot target roughly 11 mm low
near the commanded apex, then peaked after the target had started descending.
The command did achieve the fitted height. Test the existing rate-feasible
apex dwell to give the measured foot more time to rise within the same
departure and landing windows.

In the dwell-only trial, leg 0 cleared 6.43 mm. Leg 2 lost its reservation
on the first sample after commit. The previous controller samples had
qualified support mask 50. On the first owned interval a receiver's
endpoint contact bit dropped while it carried 2.36 N. Commit had retained
the triangle mask and cleared the measured toe-height reference needed
for an interval bridge. Pass the release sample's toe heights into the
reservation. The bridge remains limited to one adjacent interval, with
actual normal impulse, support margin and the existing 1 mm height bound.

With release support carried into the owner, leg 2 cleared 2.45 mm and
was back on the floor after 365 ms. At its first two loaded samples,
the estimated foot was within 0.11 mm of its release height and the
simulator measured 2.55 N and 1.23 N. The executor still waited for
the 495 ms arrival waypoint. It lost the original supporting triangle
at that deadline while the returned foot was already carrying load.

For a swing that missed its horizontal cutoff, allow the descending
vertical return to verify touchdown as soon as the foot is observed
in the 1 mm ground band. Keep the existing two fresh loaded samples and
support-triangle proof. Horizontal transfers still use the fitted arrival
window.

The nominal replay verified both lifts in 510 ms and 370 ms, clearing
6.43 mm and 2.45 mm respectively. The second landed on the first two
qualifying loaded samples and the chassis drifted 1.35 mm during its
ownership. Both focused tests passed. The unchanged control envelope
passed 294/294 swings with the reference physics digest.

One-tick timing neighbors exposed a separate entry problem. The 5 ms
earlier request reached the 0.25 m/s estimator velocity boundary and
stopped before the first lift. The 5 ms later request verified one lift
and lost support during the next release. At fallback entry the held
stance phase jumped to the end of stance. Feet with quiet issued
targets one tick earlier were then asked to move 35–140 mm at once.
Keep the timing neighbors as failed markers while addressing this
command discontinuity. The results are in the clearance-landing,
clearance-landing-early and clearance-landing-late runs in the same
artifact directory.


#### Braking continuity screen

| Braking stance policy | Nominal | Request 5 ms early | Request 5 ms late |
| --- | --- | --- | --- |
| Phase-end targets | 2/2 verified | Runtime stopped before lift | 1/2 verified |
| Hold the issued horizontal stance | 0/2 verified | 0/2 verified | 0/2 verified |
| Bound stance recentering to one reach inset per servo response time, then hold during ownership | 1/2 verified | 1/2 verified | 0/2 verified |

Holding the issued stance reduced the largest first-tick target change from
131–140 mm to 2.6–3.0 mm. It also limited peak planar speed in the first
half-second to 0.123–0.126 m/s, compared with 0.225–0.251 m/s. Both timing
neighbors completed all 9,000 samples. The static hold still left too
little measured reserve for a complete lift. Rate-limited recentering
improved exposure and also completed all three timelines. It still failed
the lift proof on every timing. Both stance trials are rejected. The
recenter patch and traces remain with the D-drive artifacts.

The nominal rate-limited trace exposed a discrepancy between motion from
the release point and physical ground clearance. Leg 2 started 0.62 mm
inside the plane, peaked at 1.49 mm above it, and was credited as a landing
by the controller. The offline verifier correctly refused it on the 2 mm
gate. The executor uses the measured release toe height as its ground
reference. A depressed release pose can therefore admit flight without
2 mm of physical separation. Subtracting the sphere radius from the
fused absolute FK height still gives 2.43 mm at the peak, so that proxy
also lacks the accuracy required to admit this step. Use independently
referenced ground clearance as the next flight-proof change and test
agreement with the simulator trace before retrying stance recentering. Keep the loaded-contact
checks, paired evidence and route gates.

#### Collision-sphere clearance as flight evidence

Physics protocol revision 3 pairs signed collision-sphere clearance with
the contacts and impulses from the same completed step. The owned WAVE
probe uses that clearance for flight and early vertical touchdown evidence.
The estimated release toe still seeds the trajectory. Missing clearance
blocks the release or interrupts an active reservation. The measurement is
scoped to the unmodified built-in flat scene. Appended scenes, disabled
ground contact, and terrain or contact corrections leave it unavailable.

The focused scorer checks that every clearance consumed by the owner
matches the corresponding leg and sample in the physics trace. The nominal
replay retained both lifts with 6.43 mm and 2.45 mm peak clearance, the same
510 ms and 370 ms ownership windows, and all 9,000 physics samples. The
largest wire-to-trace difference was 0.23 nm. The default repeated-diagonal
control passed 294/294 swings with the original physics digest. Initial
simulation startup stopped once before WAVE; the repeat reached the probe
and passed. The protocol, flat-scene serve, bridge conversion, swing
trajectory, and replay-verdict tests passed.

Artifacts are under
/mnt/d/hexapod-wsl-recovery/owned-plane-clearance.B3oUJp.

Reapplying the rejected recenter patch reproduced leg 2's 1.488 mm peak.
The controller now ended it as MissedLift and withheld the second release.
The matched trace verified that the controller received the actual
clearance, and the scenario finished all 9,000 samples without runtime
errors. The recenter patch was removed after this negative test. The
appended-scene serve test and the sonar and optical-flow IPC tests passed.

The timing-neighbor failures still bracket the verified nominal entry.
The next test should establish a measured receiving stance before allowing
the phase-end targets to move the feet. Reuse the new clearance evidence
when comparing the first two landings at each timing.

#### Receiver preparation across the contact boundary

The owned-lift qualifier now has named cases for the 38,995 and 39,005 ms
requests. A fixture test checks that the only change from the 39,000 ms
case is the time of the transition from WAVE to TRIPOD.

| Preparation trial | Nominal | 5 ms early | 5 ms late |
| --- | --- | --- | --- |
| Retained phase-end stance policy | 2/2 verified | 0/2, runtime stopped | 1/2 verified, then lost support |
| Hold issued stance XY and recruit unloaded receivers | 0/2, first lift lost support | 0/2, no release | 0/2, no release |
| Also relax issued XY toward loaded measured feet before release | 0/2, runtime stopped | 0/2, runtime stopped | 0/2, runtime stopped |
| Anchor issued stance XY in the measured world frame | 0/2, runtime stopped | 0/2, runtime stopped | 0/2, runtime stopped |
| Keep receiver targets at the measured plane during ownership | 0/2, first lift lost support | 0/2, no release | 0/2, no release |

The load-recruitment trial completed all three scenario timelines. It
reduced the largest first-tick commanded stance change to at most 3.0 mm.
The early request still produced no confirmed loaded triangle and the late
request produced no settled release. The nominal request launched R3 and
cleared the plane by 5.61 mm, then lost support after 415 ms. At launch
L1 had 28 mm of horizontal target error. The same foot was commanded
17 mm above its measured position roughly 200 ms later, lost contact, and
rose 26 mm above the plane as the chassis accelerated to 0.17 m/s. The load
and motion samples at release did not capture the tracking error the stance
controller would act on during flight.

Easing loaded targets toward the measured feet finished none of the three
timelines. All crossed the native fusion velocity envelope within 700 ms
of the request. Holding body-frame XY leaves the targets moving across the
floor as the chassis moves. Reducing a target error in that frame also
changes where the controller tries to hold the foot during the stop.

A world-frame XY anchor isolated that coordinate choice. It did not
produce a release. The 3 mm entry continuity remained, but the native
velocity envelope was crossed 490–620 ms after the request. All three
cases entered at 0.123–0.125 m/s. Only R1 carried at least 1 N
throughout the first 900 ms in all three load-recruitment cases. Other
feet need a controlled load transfer before a stance hold can reliably
arrest the body.

Using the measured plane to limit receiver target withdrawal during the
owned lift reduced peak chassis speed from 0.175 to 0.152 m/s and raised
the nominal swing clearance from 5.61 to 6.04 mm. It still lost support,
at 290 ms instead of 415 ms, and ended before touchdown. The two timing
neighbors could not release under the same preparation policy. All four
trial patches and their compressed traces are archived under
`/mnt/d/hexapod-wsl-recovery/active-runs/wave-receiver-entry.u1rLA2`.
The controller changes were removed.

The next experiment should make the gait request pending while the
outgoing WAVE owner finishes its current obligation. Check whether the
loaded feet can brake the measured body motion along their remaining
usable stance strokes, then ask the body and foothold planner for a
bounded capture. Compare the issued and measured receiver targets, normal
load, and contact loss through the brake. Once a receiving triangle carries
load continuously through a servo response window, refit the owned lift
from the new measured state. Qualify this on all three timing cases without
changing the collision clearance and loaded landing rules. That isolates
the ability to capture the body from the ability to execute the lift.

The default repeated-diagonal replay passed 294 of 294 scored swings
over 12,700 samples. Its physics digest matched the previous control.
The five focused handoff, swing, and control tests passed.

#### Pending request and stance reach at brake entry

The simulation trial retains the outgoing WAVE command while an existing
step returns, keeps issuing stance to the other feet, and fences further
departures. A fitted brake then starts from the last issued joint targets.
The fit checks issued joint reach and rates separately from the reachable
support of the measured plants. The owned lift still requires real
ground clearance, load, and touchdown. The release screen also requires
the same loaded triangle throughout a servo response window.

The level brake completed all three replay timelines without an owned
lift. The nominal first queued tick was identical to the corresponding
continuing WAVE tick. L1 already had 75 mm of commanded-to-last-issued stance
displacement at the nominal request. That displacement was present in
the continuing replay too. The queued request did not introduce it.

The drain exposed two to four candidate samples per replay near 39.30 s.
An audit at those samples reconstructed the brake using the measured
body pose, twist, and feet and the last issued joints. All six issued
anchor paths fit for 240 ms, with peak joint-rate requirements below
58% of the configured 4 rad/s envelope. Every candidate measured triangle
failed at its initial pose. Its limiting leg was L3 or L2, 0.9–2.2 mm
short of the 4 mm planning inset. The forecast for a level brake consumed
still more reach. This is a reason to prepare the receiving stance before
release. A geometry fit around issued joints alone would miss it.

A second trial used the observed height overshoot as a downward component
of the brake. In the captured candidate states it restored the predicted
inset, but trying to remove the full overshoot pushed peak joint rate to
1.56–1.74 times the 4 rad/s limit. The replay correctly declined to start
that path. A rate-constrained fit then searched between the level path
and the full height correction, using the same reach and rate checks at
each fit. The capture still requires all selected plants to stay within
the physical joint workspace and to regain the full planning inset by the
end of the proposed brake. A real lift waits for the measured inset and
sustained loaded triangle.

The rate-constrained paths began at samples 7860–7861 in all three
replays, even though the request moved by one tick either way. The
transition into the brake kept stance targets continuous. The nominal
physical response did not follow the fitted path. The chassis stayed
near 152 mm through the planned 240 ms brake, with R2 losing contact and
angular speed reaching 1.1 rad/s. Every replay crossed the existing
0.20 rad attitude guard after 270–275 ms of braking and withheld the
lift. The gap is now between the issued targets and the plant response
during braking, after geometric admission.

The final trial also blended each issued anchor toward its measured plant
within the fitted rate envelope. It lowered nominal peak planar speed
during braking from 0.156 to 0.142 m/s. It still produced zero sustained
receiving triangles and crossed the tilt guard in all three cases after
300 ms. In the nominal replay, R2 normal load fell from 4.38 N to zero in
20 ms. Its collision sphere was 26.6 mm clear of the plane by the end of
the planned brake. The chassis was at 154 mm at that point, despite the
downward body path. Anchoring the commanded motion to the initial plant
therefore did not hold the actual contacts under load.

The experiment is archived without changing the controller on this
branch. The four source patches, sampled joint-rate and reach audits,
and compressed traces are in
/mnt/d/hexapod-wsl-recovery/active-runs/wave-pending-capture.Io8kG1.
All six focused tests passed. The default repeated-diagonal control
passed 294/294 swings over 12,700 samples and reproduced the reference
physics digest.

#### Next brake qualification

Keep the queued request and uninterrupted outgoing step as the starting
point for the next trial. Qualify braking on its own before asking for
a lift. Recompute the next small stance adjustment from the paired
measured joint state, plane clearance, normal load, and body attitude.
Give support load and attitude priority over further planar braking.
Withhold motion on an invalid sample and retain the last feasible
issued stance when the experimental brake ends. The prior abort path
introduced an 88–90 mm stance target change after the tilt guard.

Check that the same support triangle carries load as body speed declines,
that tilt stays inside the existing guard, and that measured reach reserve
recovers. Use the early, nominal, and late requests for this brake-only
screen. A successful brake can hand back to the existing clearance and
loaded-touchdown executor.

#### Brake-only stance feedback

The brake-only replay keeps the pending-request drain and the rate-fitted
capture entry. It fences new lifts throughout the braking trial. Each
fresh paired sample provides the plane gap, toe FK, and contact impulse.
The controller fits a normal correction before spending any joint-rate
budget on planar braking. When the selected triangle loses load, it
pauses the planar adjustment. The refusal path holds the last issued
stance rather than rebuilding phase targets.

The separate brake score pairs every controller decision with the same
physics sample. It requires the selected triangle to carry load
continuously through the measured settling certificate, with a complete
timeline and no owned lift. Scorer checks accepted a complete supported
stop and rejected a missing load sample or a truncated brake trace. The
older lift scorer remains useful for a separate full handoff attempt.

The normal-feedback trial removed the tilt abort across all three
timings. Peak tilt was 0.153–0.158 rad, and final planar speed was
0.0011–0.0021 m/s. The selected triangle first lost load at 35–50 ms.
In the nominal run R2 remained clear after the first 240 ms. At that
point its plane target at the issued XY needed about 180 mm of femur
plane reach, beyond the 164 mm physical limit.

A second trial allowed an unsupported foot to move inward to a
rate-feasible plane target while measured supports were available. The
selected triangle also began reserving load before a receiver crossed
the 1 N floor. R2 regained contact. Its nominal peak gap fell from
18.7 mm to 5.1 mm. The selected triangle still lost load at 40–50 ms.
Nominal body height remained near 160 mm after the brake against a
140 mm command.

Biasing heavily loaded feet upward relieved the excess height in the
nominal case. It recovered to 146 mm within one second, but lost the
selected triangle's geometric margin at 130 ms while all three still
carried load. The 0.20 rad tilt guard then stopped the experiment in
each timing. All three aborts held the last issued stance with a
measured target delta of zero, compared with the 88–90 mm changes in
the earlier open-loop abort.

The nominal replay's summed contact impulses showed a persistent
roll moment about the chassis reference. The normal component alone
averaged about +0.30 N·m over the first 80 ms. Tangential impulses also
affected the pitch moment. Height, tilt and horizontal braking drew
on the same stance forces, so a separate height correction could improve
one outcome and spend support margin on another.

Shifting effort away from the measured pressure centre reduced the
nominal peak speed during the brake to 0.106 m/s and kept R2's peak
gap to 4.2–5.0 mm across the three timings. It still crossed the tilt
guard in each replay. No variant qualified a continuously supported
brake.

| Stance feedback | First selected-support failure, nominal / early / late | Tilt aborts |
| --- | --- | --- |
| Plane, normal load and attitude | 50 / 40 / 35 ms | 0/3 |
| Add reach-aware replant and receiver load reserve | 50 / 40 / 40 ms | 0/3 |
| Add braked height relief | 130 / 70 / 60 ms | 3/3 |
| Add pressure-centre correction | 90 / 75 / 75 ms | 3/3 |

All 12 replays completed 9,000 physics samples. The conventional
fallback report rejects the intentional 1.0 demand scale during the
drain and expects two lifts. The independent brake score is the
verdict for this batch. Its JSON reports, the four trial patches,
and the paired traces are in
/mnt/d/hexapod-wsl-recovery/active-runs/wave-brake-feedback.5GdC0a.
The controller in the worktree was restored. Six focused tests passed,
and the default repeated-diagonal control reproduced its reference
physics digest over 294/294 swings.

The next experiment should start reducing body demand under the
ordinary WAVE support controller, with the gait change pending. Let
the outgoing owner finish, use measured force and reachable stance
to bound the achievable acceleration and attitude correction, and
capture the stance once the measured motion is low enough. This
gives the gait a chance to establish a brakeable posture before
freezing support. Keep the continuous abort and reach-aware return
for the trial, and use the brake-only score before enabling lifts.

#### Slow down before taking ownership of stance

While the gait request is pending, the outgoing WAVE controller keeps
its ordinary support and flight decisions. It ramps down the previous
planar and yaw demand. A reduction requires a triangle carrying load in
consecutive samples and a reachable support pose over the existing
servo response interval. The clearance remaining inside that triangle,
scaled by gravity and measured body height, budgets the next demand
reduction. This geometric screen guides the request. Measured contacts
still decide whether to capture stance or permit a later lift.

With WAVE scheduling left active for the entire approach, demand
reached zero after 195–220 ms across the three timing cases. Measured
motion became low enough to start draining at 315–330 ms. The nominal
body speed reached 5.5 mm/s. Ordinary WAVE still scheduled new swings
at zero demand, and none of the three runs observed six feet both
commanded in stance and physically in contact on the same sample.
All three completed 9,000 samples with no brake admission. The next
variant closes new departures at the measured low-motion boundary
and lets the outgoing swing finish under the ordinary WAVE controller.

The departure fence allowed all three replays to enter the brake after
the outgoing motion had slowed. Brake-entry planar speed was
0.003–0.024 m/s. The nominal case finished near 0.006 m/s, with peak
tilt 0.022 rad and all six feet within 0.3 mm of the plane. Its first
selected triangle lost load after 5 ms. The two neighbouring timings
lost their selected triangles at 15 and 10 ms, and the early case
reached the tilt guard late in the hold.

The next trial required a commanded full stance and a loaded triangle
across one servo response interval before capture. It preferred the
feasible triangle with the strongest weakest foot. All three entered
the brake and avoided the tilt guard. The selected triangle lasted
15, 200 and 45 ms for nominal, early and late. No case achieved the
full settling certificate. The nominal trial entered at 0.008 m/s
with peak tilt 0.017 rad. Its loss was a brief loading interruption
with the feet still close to the plane.

A hold-only control from the same admission point tests whether the
remaining disturbance comes from reshaping the stance after the
ordinary WAVE controller has already slowed the body.

#### Grounded hold after slowdown

Holding the last issued stance at the same admission point kept peak
tilt below 0.053 rad in all three cases. Final planar speed was
0.0010–0.0032 m/s. The first-triangle brake gate still failed in each
case. The nominal R2 interruption repeated after 15 ms with 1.018 N
averaged over the simulation interval, but no manifold at its end
and only 0.006 mm of clearance. The early case included a genuine
load dip to 0.278 N on a foot that still touched the floor. The late
case also lost a manifold despite significant interval impulse.
This is consistent with the simulator accumulating impulses across
substeps and reading the manifold at the response boundary.

All three later produced a fresh uninterrupted 80 ms certificate.
That certificate includes the existing reach and low residual
motion checks and was cross-checked against the raw contacts and
planar speed for the whole window. The nominal case reached it
after 2.245 s on triangle 50, the early case after 0.410 s on
triangle 37, and the late case after 1.575 s on triangle 38.
These are renewed proof windows during the grounded hold. The
earlier uninterrupted verdicts remain failed.

The simulation-only implementation and independent brake scorer
are checkpointed on experiment/wave-approach-brake at b5e4d33.
The matched traces, scores, and four trial patches are in
/mnt/d/hexapod-wsl-recovery/active-runs/wave-approach-brake.fQG6BG.
The work branch retains the existing controller. Six focused tests
passed and the default replay reproduced 294/294 swings and the
reference physics digest.

Reacquire support after the stop before attempting an owned lift.
At the first renewed certificate, the nominal and late replays
already had a donor that was unloaded across two samples. The
early replay had none at that instant. Any lift still requires
current donor unload, the fitted joint-rate path, physical
clearance and confirmed loaded touchdown.

#### First owned lift after the grounded hold

The simulation probe admits a donor after a fresh 80 ms window with
all six feet planted, the same three receivers carrying load throughout,
and two consecutive unloaded samples for the donor. The controller
retains the existing reach and motion gates. The replay independently
pairs the support certificate and release with raw collision contacts
and normal impulses. The original brake verdict still measures
uninterrupted support from brake entry.

The first release trial exposed a one-sample discrepancy. Nominal and
late release credited the preceding interval even though an unselected
foot was absent at its first endpoint. The controller now requires
full stance and contact at both endpoints. The independent scorer
rejects stale certificates, missing load samples and incomplete stance
windows. Release proof and ownership passed on all three timings.

When a lift failed, the ordinary stance phase previously moved the
donor's next Cartesian target by 168 mm in the nominal run and 159 mm
in the late run. The recovery governor could also publish ordinary
STAND targets on support loss. The experimental hold now preserves
the last issued pose across both kinds of termination while the
existing recovery governor and safety checks remain active. The
target change at termination was zero on the donor in all three
replays, within trace precision. All three completed 9,000 samples.

| Request timing | Donor | Receiver mask | Peak raw clearance | Terminal outcome |
| --- | --- | --- | --- | --- |
| Nominal | L2 | 50 | 0.46 mm | Support lost |
| 5 ms early | R3 | 38 | 1.74 mm | Support lost |
| 5 ms late | L2 | 38 | 0.33 mm | Missed lift |

Each replay verified zero of the two required lifts. The same 2 mm
physical clearance and loaded touchdown criteria apply. Ranking
the existing rate-feasible fits by clearance still yielded only
an 8 mm commanded apex for nominal and late. The measured L2 foot
moved about 20 mm horizontally while its measured height barely
changed. At nominal apex the femur and tibia differed from their
last issued angles by 0.15 and 0.19 rad. The early run reached a
higher commanded apex but lost support before proving flight.

#### Vertical lift and return at fixed XY

The next trial kept the issued XY throughout the move and used the
raw collision-plane gap to set the return height. This removed the
horizontal retarget towards the measured foot during descent. It
kept the same rate envelope, 500 ms flight slot, support proof and
clearance gates.

| Request timing | Verified lifts | Peak raw clearance | Result |
| --- | --- | --- | --- |
| Nominal | 1/2 | 4.79 mm | L2 reached loaded touchdown at 455 ms and ended at 500 ms |
| 5 ms early | 0/2 | 1.76 mm | R3 lost supporting load before clearing |
| 5 ms late | 1/2 | 4.74 mm | L2 had confirmed clearance and loaded touchdown |

All three replays completed 9,000 samples. There was no second launch
in nominal or late. The controller reported zero certified samples
after the successful touchdown, despite all six manifolds being
present on 353 nominal samples and 385 late samples. When an offline
estimate included rotation in the same residual toe-travel bound,
the longest uninterrupted run for any fixed loaded triangle was
16 sample endpoints in each replay. The 80 ms certificate at 5 ms
requires 17 endpoints. The estimate uses raw simulator foot radii
and the controller pose trace; the runtime remains the source of
the reach and complete support checks.

The next batch should prepare the post-touchdown stance for the
next owner. Feed measured normal loads, foot height and residual
body motion into a bounded grounded adjustment, then verify a fresh
certificate before moving another donor. Use the same ingredients
to prepare the early timing's R3, whose rise loses support. Start
with the verified fixed-XY path and screen the preparation against
the quiet hold. Keep the 2 mm lift gate, raw touchdown proof,
servo-rate bounds and exclusive ownership.

The opt-in source is on experiment/wave-approach-brake at 49c32af.
The dependent route and the original WAVE swing-clearance screen
remain failed. The diagnostics and four matched trial sets are in
/mnt/d/hexapod-wsl-recovery/active-runs/wave-reacquired-lifts.3yQ97b.
All six focused CTests passed after the final build. With the probe
disabled, the 12,700-sample repeated-diagonal replay passed 294 of
294 swing checks and matched the reference physics checksum.

#### Receiver commands during the owned lift

The grounded hold supplies the last issued stance targets. During
an owned lift, a later normal-load controller can extend lightly
loaded receivers after those targets have been traced. The issued
commands showed receiver changes of 5.0 mm in nominal and 8.0 mm
in late, even though the body trace appeared to hold them. Landing
also left the donor 7.2 mm and 9.5 mm away from its pre-lift target
respectively. The post-touchdown quiet hold therefore preserves a
different stance.

Preventing that downstream load adjustment left the receiver targets
fixed and proved R3 flight and loaded touchdown 5 ms early, at 4.53 mm
clearance. At the sample where the previous early trial lost L1, the
fixed receivers retained 1.92 N on L1. The other timings regressed.
Nominal cleared 4.46 mm and reached loaded contact, then lost support
before ownership ended. Its L1 and R2 loads fell to 0.66 N and 0.96 N
on the same sample, and no permitted alternate triangle covered the
interval. The late timing lost support at 170 ms with peak clearance
only 0.02 mm. The comparison shows that a fixed-pose policy can solve
one handoff timing while the same policy removes useful load
redistribution in another. The frozen-receiver patch was rejected.

The early replay with fixed receivers produced one new support
certificate at 44.800 s, 365 ms after landing. Only 100 ms remained
before the case's STAND request, less than the 500 ms slot for a
second fixed-XY lift. This run is evidence about the first lift,
with the original route deadline intact.

#### Restore the landed foot with load proof

The next trial kept the in-flight receiver controller. After a
verified first touchdown, it moved only that foot toward its
pre-lift target. Other feet had to offer the same loaded triangle
across two observations, with six feet still planted. Each issued
increment was checked against the existing directional joint-rate
limit and could pause if measured support changed.

The adjustment preserved both verified first lifts. L2 moved
3.83 mm toward its original target in nominal and 2.66 mm late.
Neither reached that target. The nominal landed foot took 5.1 N
while L3 fell to 0.9 N. The fixed other-foot support graph no longer
provided permission to finish the move. Requiring the whole pose
to be restored trapped both attempts in the return stage.

The paused stance itself had a different loaded triangle. An offline
screen with all six raw manifolds, the raw load threshold and the
combined translation-and-rotation bound found runs of 35 nominal
and 81 late endpoints on mask 28, now including the landed L2. Other
feet were unloaded for two consecutive observations during these
runs. The next trial therefore allows a pause to earn a new
certificate independently of whether the previous pose was reached.

#### Accept measured support after a pause

The return now stops seeking the previous pose once its current hold
earns a fresh certificate. Only held sample intervals can count
toward the 80 ms requirement. A command adjustment resets the
certificate window. The same unloaded-donor check applies for a
second start.

The 5 ms late replay produced the first proven second release.
R3 started 540 ms after L2's loaded exit, with fresh support on
mask 28. It cleared 5.77 mm. Raw contact and load confirmed its
return at 42.465 s, but the executor kept ownership until its
scheduled descent finished. At 42.520 s it lost support before
that scheduled finish. The second flight and ground contact were
measured, while the owned-lift verdict stayed red.

Nominal still had no second certificate. Applying the existing
160 mm femur-plane reach limit to the measured FK reduced the
longest candidate window from 35 endpoints to at most one. R2
measured 160.11–160.65 mm on the otherwise eligible samples,
and other candidate triangles included L3 or R3 outside the
same limit. The reach reserve is the blocker there. A small
grounded body-pose correction can be screened against the
existing reach, load and tilt constraints in the next batch.

#### Finish fixed-XY returns on measured touchdown

The final variant allows an opted-in fixed-XY return to finish
once descent has started and the raw plane gap, loaded donor
and same support triangle pass on two fresh samples. Full flight
proof is required. A horizontal stroke still uses its fitted arrival.
The focused executor test covers both cases and a break between
the two loaded observations.

| Request timing | Verified lifts | Outcome |
| --- | --- | --- |
| Nominal | 1/2 | L2 cleared 4.79 mm and finished on loaded contact at 455 ms. The hold produced no second launch. |
| 5 ms early | 0/2 | R3 reached 1.76 mm and lost support. |
| 5 ms late | 2/2 | L2 cleared 4.74 mm and finished at 455 ms. A fresh triangle 28 admitted R3 475 ms later. R3 cleared 5.74 mm and finished at 415 ms. |

All three timings completed 9,000 physics samples. The late timing
passed the serial-lift screen. Its separate swing-clearance failure
still blocks the complete case. The final build passed the focused
swing and qualification checks. With the probe disabled, the
repeated-diagonal replay matched its reference checksum across
12,700 samples and 294 swing checks.

The nominal reach miss calls for restoring the loaded triangle's
kinematic reserve before the next launch. The early receiver
problem calls for keeping a usable alternate triangle during
the first lift. Keep both as separate experiments with the
current measured arrival, load and clearance gates.

The prototype remains opt-in on experiment/wave-approach-brake
at 430e5d5. The four matched trial sets, patches and logs are in
/mnt/d/hexapod-wsl-recovery/active-runs/wave-restore-stance.jXBGb7.

#### Recover nominal reach in the grounded stance

The experiment admits a small vertical body adjustment after the
first owned touchdown. The same loaded triangle must be present
on two consecutive samples with six feet planted and the existing
residual body-motion check satisfied. For each observed triangle,
the planner holds the measured foot locations and searches for the
smallest world-vertical drop that fits the existing reach annulus.
One common offset is then applied to all six issued stance targets.
All six commands must pass inverse kinematics and the existing
directional joint-rate check before any of the offset is issued.

The adjustment is limited to 4 mm total and cannot request a drop
below the commanded body height. It waits a servo response interval
between corrections and clears the support dwell after each move.
A second donor still needs the full 80 ms certificate and two
unloaded samples. The experiment is opt-in and runs in the native
physics-sim handoff probe.

An offline check of the previous nominal replay found that mask 28
needed about 0.06–1.05 mm of vertical correction on the otherwise
eligible samples. R2 was the most frequent reach blocker. The live
trial used mask 28 and issued corrections of 0.087 and 0.180 mm.
After the second correction, measured R2 reach was 159.959 mm
against the existing 160 mm limit. The three receivers moved less
than 0.10 mm horizontally in that correction's next 80 ms.

Nominal then launched a second owned lift. R3 cleared 4.65 mm,
then R2 and L3 both lost raw contact and normal impulse at 265 ms
before the second touchdown. R2 had 5.55 N just one sample earlier.
L1 was still lightly loaded at 0.44 N when support was lost,
although its target moved 9.91 mm during the lift. No loaded
alternate triangle remained. The +5 ms case retained its
two verified lifts. The −5 ms case still lost support during
the first lift.

The remaining swing-clearance report in the +5 ms run is separate
from the owned lifts. It scores R1 at 39.295–39.320 s during the
zero-demand approach. The scheduled phase briefly leaves stance,
while the controller emits stance kinematics, denies departure,
and observes continuous contact. On handback R1 still carries
3.72 N. The case records this as `no_swing_command`. The clearance
score was left intact for these comparisons. A separate audit can
track denied departures explicitly and keep clearance checks for
every issued swing.

#### Hold the prepared receivers through the next lift

The second trial kept the established receiver commands during
the lift authorized by the grounded reach correction. The model,
load evidence, support polygon, clearance gate and landing checks
were identical. This change applies to a lift with a completed
body adjustment. The first lift and the late replay kept the
existing receiver policy.

| Request timing | Verified owned lifts | Result |
| --- | --- | --- |
| Nominal | 2/2 | L2 cleared 4.79 mm, then R3 cleared 4.46 mm and confirmed loaded touchdown 425 ms after the second release. |
| 5 ms early | 0/2 | R3 reached 1.76 mm and lost support on the first lift. |
| 5 ms late | 2/2 | L2 and R3 cleared 4.74 mm and 5.74 mm and confirmed loaded touchdowns. |

The nominal second release used the same mask and sample as
the adjustment-only run. It verified the full 80 ms support
window. All five receiver targets matched their start positions
at the end of the second lift, including L1, whose target had
previously moved 9.91 mm. All three replays completed 9,000
samples. The separate swing-clearance report remains failed
in all three.

The next locomotion experiment is support preparation before
the early lift. Its two qualified support triangles both depended on
L1, so the preparation should seek a genuinely loaded alternate
triangle before release. Evaluate the blocked R1 phase in the
clearance scorer as a separate check.

The prototype remains opt-in on experiment/wave-approach-brake
at fd6d376. Paired traces and patches are in
/mnt/d/hexapod-wsl-recovery/active-runs/wave-grounded-reach.5v72XV.
All six focused CTests passed. With the probe disabled, the
12,700-sample repeated-diagonal replay matched its reference
physics checksum and passed all 294 swing checks.

#### Prepare an alternate for the early first lift

In the 5 ms early replay the first 80 ms certificate arrives at
39.815 s. The confirmed triangles are 37, 38, 49 and 50. Every one
uses L1. R3 carries 1.51 N at this point, so its release proof
is unavailable. Waiting in the same stance eventually admits R3
at 44.035 s, with triangles 38 and 50 still sharing L1. The case
requests STAND at 44.900 s.

The measured geometry at the first certificate admits mask 28
as an alternate to 38 for R3. It has about 20 mm of excess
polygon margin and excludes the L1 and L3 feet common to the
certified alternatives for R3. Its L2 foot sits at 161.8 mm
in the femur plane, outside the existing 160 mm reserve.
L2 carries 0.25 N. Both reach and actual load therefore have
to improve before mask 28 can be an alternate.

The probe starts preparation only after a first complete support
certificate with no already-unloaded donor. It looks for two
triangles across the five remaining feet. The backup must avoid
the compulsory feet of the donor's existing certified triangles.
The standing triangle must continue to carry observed load
while a common vertical body adjustment restores reach. The
backup may then ask for a small normal preload on its lightest
foot. Preload and body travel retain the existing rate limits.
Both triangles still need the full measured 80 ms window before
the booked donor can depart. The ordinary two-sample donor unload
and the independent flight and landing checks still apply.

The first pair-selection control chose L2 as donor with masks
37 and 50. Both depend on L1. It issued no adjustment and never
found matching donor unload and support across the two masks.
Filtering for an alternate that avoids the compulsory receivers
selected R3 with masks 38 and 28.

Vertical reach adjustment alone used the full 4 mm command budget.
The alternate appeared in 472 raw samples but never held a full
certificate. L2 was outside the reach reserve in 457 of 461 samples
after the last correction had time to settle. Its median reach
was 160.529 mm and median load was 0.836 N in that interval.

A second trial allowed a bounded planar body shift when the vertical
adjustment could no longer fit. It used both support polygons to
bound the translation and checked the rates of all six joints
together. Four corrections totalled 2.02 mm of commanded travel.
After the last correction settled, L2 stayed within 160 mm for
the rest of the hold. Its median reach was 159.806 mm and its
median load was 1.277 N. The longest qualifying window was six
sample endpoints after that correction. The raw loss of contact
affected receivers as well as R3. An offline check that omitted
the donor from the dwell still found at most 11 qualifying
endpoints across the whole replay. The current proof needs 17.

#### Build load reserve and prefer observed support

The next preparation targeted half an equal share of receiver
load, using the same reserve policy as the in-flight receiver
controller. The acceptance floor stayed at 1 N. It earned both
certificates and started R3 at 42.870 s, 1.165 s earlier than
the previous first attempt. An independent audit verified 17
consecutive raw endpoints for both masks 38 and 28. R3 cleared
4.45 mm and lost support at 300 ms during descent.

At the terminal sample L2 and L3 both lost endpoint contact,
but the interval still carried 1.12 N at L2 and 2.58 N at L3.
The executor had switched earlier from 38 to geometric mask 26.
At the previous sample it had preferred an interval on 26 even
though a qualified triangle with live endpoint contacts was
available. This consumed the single allowed interval before
the next endpoint gap.

The prepared-pair experiment now prefers a qualified live
triangle when the current endpoints disappear. It prefers one
of the two prepared masks when both offered choices carry load.
If no live replacement exists, the same single measured
interval bridge remains available. The executor test checks
that a measured replacement preserves the bridge for the next
sample and a second consecutive interval still fails.

The final early replay launched R3 with primary 38 and alternate
28. The replay scorer independently verified both raw load
windows. R3 cleared 4.45 mm and ended on confirmed loaded touchdown
after 415 ms. The nominal and 5 ms late replays retained both
verified lifts and matched their preceding physics checksums.
All three completed 9,000 samples. Six focused CTests passed.
The default repeated-diagonal case reproduced its physics
checksum over 12,700 samples with 294 of 294 swing checks passing.

The early case still withholds a second lift. It produced zero
new certificates between the first touchdown and the STAND
request. All six contact endpoints were present on 192 samples,
but reachable triangles 49 and 50 ran for at most eight consecutive
qualifying endpoints under the full-stance requirement. R2 and L2
were the common intermittent endpoints and neither belongs
to masks 49 or 50.

An offline screen kept the raw endpoint, load, reach and residual
motion checks on the selected receivers. It also required any
non-receiver without a contact endpoint to stay within 1 mm of the
plane. Masks 49 and 50 then ran for 27 and 25 sampled endpoints.
The first candidate for L2 still had two unloaded contact samples
and all six contacts at the release boundary, at 44.090 s. This
identifies a post-touchdown evidence question to test separately.
The current prototype still requires all six endpoints throughout
the dwell. The original 44.900 s stop and all flight gates remain
in force.

The broader clearance report still fails. In nominal, the issued
L3 swing at 39.150 s departed from 3.63 N and stayed on the plane
through its scored middle. The early and late misses refer to a
scheduled R1 phase that stayed in commanded stance. The three
cases retain their strict route verdicts.

The prototype remains opt-in on experiment/wave-approach-brake
at f561692. The five trial sets, patches and paired traces are in
/mnt/d/hexapod-wsl-recovery/active-runs/wave-prepare-support.Es2QEk.

#### Confirm the second early lift from receiver load

The opt-in receiver dwell is available after the first prepared
lift lands. It requires 80 ms on the same measured triangle with
the existing loaded endpoint, reach, polygon and motion checks.
All six feet must retain issued stance throughout that window.
The other feet must stay within 1 mm of the measured plane.
At release, all six manifold contacts and both unloaded donor
observations are still required. An adjustment or missing sample
clears the dwell.

The independent replay audit joins each raw endpoint to the
issued stance that preceded it. Its seeded checks reject missing
receiver load, a held foot outside the band, loss of issued stance,
an incomplete all-contact boundary and a missing donor unload
sample. It requires the earlier prepared lift to be verified.

The 5 ms early case released L2 at 44.090 s on mask 49. Across
the 17 endpoints, its three receivers carried at least 2.99,
3.68 and 3.57 N. The largest absolute gap on a held non-receiver
was 0.148 mm. R2, L2 and L3 had eight, two and one absent
intermediate endpoints respectively. All six contacts were present
at release. L2 cleared 4.70 mm and confirmed loaded touchdown
at 44.545 s, 355 ms before the scheduled stop.

All three timings completed the 9,000 samples and verified both
owned lifts. Nominal and late matched their prior physics
checksums. Six focused CTests passed, and the default 12,700-sample
replay matched its reference with 294 of 294 swings. This stage is
checkpointed on experiment/wave-approach-brake at 55cf514 under
the simulation-only `--wave-receiver-dwell` switch.

#### Separate withheld phase slots from issued swing clearance

The strict route report retains all scheduled phases. The owned-lift
probe now reports a withheld slot separately when it has no issued
swing, occurs during the zero-demand approach, and has valid safety
hold and stance commands over the full interval. Raw physics must show
load above 1 N and a foot within 1 mm of the plane. Contact is required
at the preceding and closing endpoints. An isolated missing interior
endpoint requires measured load over the interval. Consecutive missing
endpoints, missing load, or an issued swing keep the clearance miss.

Both timing neighbours pass the focused probe under that check.
R1 remained in stance for 30 ms in the early replay and 25 ms late.
The late slot included one missing interior endpoint while R1 still
carried 3.04 N. The nominal probe still fails clearance. All three
physical checksums match the receiver-dwell run. The strict route
verdicts remain failed. The complete focused CTest set passed again.

The nominal L3 miss is an issued swing at 39.150 s under
3.63 N of load. The initial requested target was 46.4 mm higher
than the preceding issued foot position, while the foot stayed
on the plane through the scored middle. Stance kinematics briefly
resumed during the slot. Once body demand reached zero it issued
swing targets again, including a 31.3 mm rise request at 39.250 s.
The raw foot first reached the 1 mm clearance gate 140 ms into
the 165 ms slot.

A separate controller experiment required measured unload on new
departures during the approach and held any vetoed slot in stance.
It removed nominal's clearance miss, but nominal never reached
a lift certificate. Early and late attempted one lift each
and lost support before landing. All three scored zero verified
lifts under this version, so the approach change was reverted.
The remaining control problem is planning a feasible, continuous
departure during approach without compromising the settled
support that feeds the owned lifts.

The scored prototype is at 44f2fd2 on experiment/wave-approach-brake.
The replays and rejected approach patch are in
/mnt/d/hexapod-wsl-recovery/active-runs/wave-receiver-dwell.j1GHXS.

### Own WAVE departures during the moving approach

The immediate failure is the issued L3 swing at 39.150 s. The foot was still
carrying 3.63 N at departure and did not reach 1 mm of clearance until
140 ms into a 165 ms slot. The output switched back to stance partway
through the slot. Requested height therefore overstates physical lift.
Withholding every loaded departure removed this clearance miss, but none
of the three replays verified a prepared lift afterwards. The approach has
to leave a viable support state for the next exchange.

The two prepared lifts per timing demonstrate the value of measuring load
transfer and reach before releasing. Receiver contact, carried load,
donor unloading, physical clearance and loaded touchdown describe
different events. Preserve their sample identity. Keep intentional holds
in route progress accounting and score issued swings on physical
clearance. The fixed-position probe does not qualify a moving gait change.

1. Start with the recorded L3 approach and its timing neighbours. Take
   one snapshot of the issued joints, world anchors, body motion and
   contact evidence. Treat the WAVE phase as a proposal. Evaluate the
   slowdown and candidate support for the same time horizon as the swing.
2. Give one owner the decision from preparation through loaded touchdown.
   Keep the donor planted during preparation. If unloading and a continuous
   rate-feasible swing cannot finish inside the original window, continue
   along a supported brake path. A refusal must explain the binding
   constraint and leave a viable next exchange. Keep fault priority and
   the existing deadlines.
3. After release, verify actual clearance before advancing travel. Preserve
   the receiving anchors and settle or execute the owned return when the
   intent changes. Advance the scheduler from the achieved landing and
   recheck support before the next departure.
4. Compare nominal and ±5 ms against the retained replays. Require an
   explicit approach outcome, sound support and clearance, both later
   lifts, and the unchanged strict route score. Check the unchanged
   repeated-diagonal reference separately. Once the approach is repeatable,
   qualify moving WAVE-to-TRIPOD, airborne stop and reversal, and restart.
5. Reuse the exchange contract across fixed gaits before considering
   automatic selection. Measure per-exchange progress, time waiting for
   support, slip, unused stroke, and the limiting joint. Use those
   observations to distinguish excess conservatism from infeasible speed
   and to qualify the operating envelope.

The first implementation is simulation-only. The recorded experiments
establish neither a general torque shortage nor a reason to change the
clearance and safety limits. Physical validation remains deferred.

#### First implementation and matched-contact replay

The new approach planner is exercised with the simulation-only
--wave-approach-plan-shadow switch. It fits fixed stance and a
clearance-first vertical departure against one braked body path.
It budgets receiver reach and rate from the last issued joint targets,
forecasts support from measured feet, and reserves the two loaded
touchdown samples inside the remaining swing window. A loaded donor,
another issued flight or an unqualified receiving triangle prevents a
new swing proposal. The forecast has no authority over live targets.

Use the consecutive moving contact observations before the settled-lift
speed screen. Reusing the stationary dwell certificate hid triangles 49
and 50 at nominal sample 7831. With moving evidence, triangle 49
(R3, R1, L1) fits fixed-stance braking over the 147.3 ms remaining slot.
L3 carries 3.63 N, and R2 is still issuing swing. The next snapshot
cannot decide from the scheduler alone. It needs the outgoing flight
owner, the receiver's usable remaining travel, and the observed load
transfer before L3 can leave.

Take the forecast into execution in two steps. First fit a continuation
that drains the already-issued swing, retains the other world anchors,
and carries through the existing braking response and its load proof.
Verify the full path with the original deadlines and hand back measured
touchdown. Then admit a new lift only after that owner has settled and
the next donor releases with a fresh measured support reserve. A brake
forecast through the current slot alone leaves the stop and next
exchange open. The prior blanket veto remains rejected.

For stride work, a short forward replay joined 15 strides to servo
capacity. Peak simulated demand was about 57% of available torque with
zero saturations, while the tibia commonly limited joint rate. That
single point supports checking workspace and rate budget before adding
torque or stride length. Use actual contact boundaries and separate
clearance, waiting, slip and useful travel. Keep higher-speed strafe,
independent cadence and broader RIPPLE work in the operating-envelope
campaign. Physical headroom remains deferred.

The final planner build passed six focused CTests. The nominal and
±5 ms replays each matched the earlier 9,000-sample physics checksum
and verified both prepared lifts. The nominal approach clearance
miss and all three strict route failures remain. The reference
repeated-diagonal run matched all 12,700 samples and cleared 294 of
294 swings. The shadow implementation and tests are at 7a75dc9.
The comparison JSON and compressed traces are under
/mnt/d/hexapod-wsl-recovery/active-runs/wave-owned-approach.Gq6liO.

#### Execute an inherited approach return

The simulation prototype records the deadline as the ordinary WAVE
flight first reaches the issued targets. It can adopt that foot only
after consecutive raw airborne samples and only when a supported brake
and a rate-feasible descent fit together. The original deadline includes
the existing landing allowance. Contact proof spends two samples of
that budget. On adoption the other feet retain world anchors through
the brake. A measured loaded touchdown transfers the donor from its
continuous issued pose and leaves the grounded capture screen in charge
of rearming.

The fixed-XY fit refused R2 at sample 7831. Triangle 49 supported the
brake but the outgoing foot had only 111.2 ms left, including contact
proof. Starting at the first paired clearance evidence moved the first
R2 calculation to sample 7820, with about 166 ms left. The earlier
check and inward reach projection still did not certify R2 on the
recorded route.

The late trace exposed a distinct timing loss on L3. An inward fit
took ownership at 40.307 s on triangle 49. The first loaded contact
was 5.14 N at sample 7873. The second loaded sample was beyond the
original 40.369125 s deadline, so the owner timed out and the two later
lifts did not run. A return from an already airborne foot now has its
own descent-only timing and selects the earliest rate-feasible point
on the command cadence. The two-sample proof still fits inside the
original deadline. The fitter can also test a landing on the current
tibia-bend arc and a brake path that brings the body toward the
requested height.

The integrated descent-only build adopted R2 in the +5 ms replay.
Adoption started at 40.072 s with 2.92 mm of measured clearance.
The foot continued upward to 17.34 mm despite the descent command.
Its first loaded raw contact was 5.10 N at 40.272 s, 3.842 ms past
the inherited deadline. The second confirmation could not fit.
The other two cases retained the reference physics.

The final experiment gave the return fitter both existing joint
profiles. It samples the actual world trajectory at the control cadence
and chooses the earliest rate-feasible arrival for the selected
foothold. Nominal still refused an R2 return. The −5 ms case adopted
L3 and ended above the plane without touchdown proof. The +5 ms case
still timed out on R2. Both timing neighbours lost their two prepared
lifts. Six focused CTests passed, and the unselected repeated-diagonal
reference matched the 12,700-sample digest with 294 of 294 swings.
Intermediate trials that reused a prior executable after a compile
error are excluded from these results.

Disposition: keep the prototype on experiment/wave-owned-approach-return
with the experiment opt-in. The strict route remains open. Artifacts,
including raw R2 contact samples and the final trial comparison, are in
/mnt/d/hexapod-wsl-recovery/active-runs/wave-owned-return.kbA2iY.

The next admission condition belongs at departure. Reserve a reachable
loaded return together with the planned support and body path before an
ordinary WAVE swing spends the joint budget. Estimate completion from
the measured joint position and velocity as well as the last issued
reference. Treat the forecast as a remaining-travel check and continue
to require raw loaded contact to hand back. The trace at the late
takeover separates those requirements: support and a legal commanded
trajectory were present, yet the actual foot rose by 14 mm before
descending. Target arrival alone cannot certify the remaining flight.

#### Reserve touchdown time from the measured joint response

The simulation timing screen propagates the existing free-joint servo
response from measured position and velocity along the issued world
trajectory and its moving body path. It predicts when the toe clears
and returns to the plane band, and budgets the two contact observations
inside the original deadline. Raw contact, measured load and a current
support triangle still provide release and handback evidence.

The fitted departure search tries earlier arrivals at the control
cadence. It preserves the committed window, world foothold and clearance
cutoff, and screens reach and rate for both horizontal travel and the
vertical fallback. This allocates time to settling before release.
The same timing forecast screens inherited returns, whose deadline
comes from their first issued swing.

The return audit bit-matched all three prototype replays. It found no
plane-band arrival by the deadline for either takeover that timed out.
It forecast a 24.3 mm peak clearance for the late R2 return. The raw peak
was 17.3 mm. This is useful refusal evidence for that transition, with
substantial error in the free-joint peak estimate.

With the simulation gate enabled, both timing neighbours declined the
failed takeovers and each recovered its two prepared lifts. Their
9,000-sample checksums match the earlier supported-approach replays.
The nominal case also kept its reference checksum and two prepared
lifts. Its earlier ordinary L3 clearance miss and the strict route
failures remain. The world-frame departure check applies where the
coordinator has a fitted world trajectory. The ordinary phase-driven
departure still needs that trajectory and ownership before release.

The final build passed six focused CTests. The reference cleared
294 of 294 swings with the same 12,700-sample checksum. On the staged
departure replay, the audited fit had no predicted return to the plane
band. It lost its receiving triangle 15 ms after release. The gated
fit committed with 10 ms of predicted confirmation slack and kept
the triangle for 90 ms. At sample 9190, R1 carried 2.35 N over the
interval and its toe stayed within 0.06 mm of the plane. The raw
manifold endpoint was absent for that sample and returned at 9191.
The executor reported support lost, so the staged route remains a
separate qualification screen.

The matched physics comparisons, focused tests and retained traces are
in /mnt/d/hexapod-wsl-recovery/active-runs/wave-plant-timing.7HdW9T.

Enabling the existing one-sample support bridge carried the release
through the R1 dropout and three later isolated dropouts. The same
departure reached 145 ms before a second consecutive absent R3
endpoint ended the owner. R3 still carried 2.72 N and 2.04 N on samples
9200 and 9201. At the latter sample the outgoing foot contacted with
2.99 N, too late to provide the two-sample loaded handback before the
receiver reservation failed. The route still requires an established
alternate receiving triangle or a feasible release prepared earlier.
Keep the per-sample support and touchdown proof rules.

#### Plan and certify an alternate receiving triangle

The simulation experiment separates geometric preparation from measured
release. It intersects the two inset support polygons and selects the
nearest body position in the shared region. It keeps the primary
polygon valid during the adjustment and checks the fixed-foot reach
and directional joint rates over the preparation budget. The release
screen requires the same alternate to have fresh endpoint contact,
load and a reachable stance path on two consecutive observations.
The alternate excludes the primary receiver identified by the reach
forecast, or the weakest projected receiver when no limiting leg
is available. The motion proposal remains observation-only.

At the recorded L3 release the primary was mask 25 (R3, L2 and R1).
R2 was still airborne. The nearest overlap that could replace R3 used
mask 44 (R2, L2 and L1) and needed an 18.6 mm body shift. None of the
11 release evaluations could fit that preparation or certify an
alternate from measured support. The audit retained the original
physics and support loss. Requiring proof withheld the stage at
that point. It completed the replay with 290 of 297 swing clearance
checks, and the owned loaded handback remained unexercised.

The reference with the experiment off cleared 294 of 294 swings.
The six focused CTests pass. The tests check the minimum overlap
shift, rate refusal when its slot is spent, and the absence of a
replacement when only the primary is available.

The booking audit separated the limiting mechanisms at sample 9145:

| Primary receiver to replace | Alternate | Minimum body shift | Preparation result |
| --- | --- | ---: | --- |
| R3 | R2, L2, L1 | 15.8 mm | R3 exceeds command rate within the 80 ms preparation window |
| L2 | R3, R1, L1 | 32.9 mm | L2 exceeds command rate within that window |
| R1 | R3, L2, L1 | 0 mm | Joint path fits, with only 0.28 N measured on L1 at booking |

By release, the R3 replacement with the 18.6 mm shift exhausted R3's
stance reach. The model checks command travel from issued anchors and
uses measured anchors for the polygon, so a joint tracking offset
cannot create geometric margin. The trace identifies the first
binding leg separately from the geometry result.

Prepare the R3 replacement before the exchange is booked. Keep R2
available to land earlier and give the body path time to reach the
shared support region while R3 still has stance reserve. Check the
primary and alternate on the new measured pose before authorising
L3. A longer one-sample bridge would leave the reach and placement
problem in place.

The three variants and source contact samples are retained under
/mnt/d/hexapod-wsl-recovery/active-runs/wave-alternate-support.WaRsBj.

#### Prepare the alternate during WAVE entry

The earlier entry trial fences new departures at the TRIPOD-to-WAVE
request while issued swings return. The first request nominates the
outgoing leg from the scheduled preview. Once the prospective support
feet are near the plane, the planner evaluates the primary under the
requested WAVE motion and fits a transfer before the existing drain
deadline. Issued anchors preserve command continuity. Measured anchors
define the support polygons, and fresh contact and load confirm them.

The first replay scheduled a replacement for R1 while R3 stayed in
both triangles. That replay missed a native control deadline during
the preparation search. The second replay kept the ordinary stance phase,
made one path fit per observation, and evaluated the requested motion.
That surfaced the intended R3 replacement in eight consecutive
observations, beginning at sample 9133. R2 was 0.22 mm above the plane
with zero contact impulse, and R3 carried 4.20 N. The 14.13–16.36 mm
body transfer was blocked by R3's reach even with 325–360 ms available.
When the forecast later selected R1 as the risk, the trial accepted
a different alternate and handed back to a booking for L1. The route
aborted later, clearing 246 of 249 scored swings.

A replay of the first checked pose identified an issued-to-measured R3
foot error of 47.2 mm. With the issued anchor, the planar transfer
remained reachable for 230 ms of the 360 ms path. Using the measured
anchor made the full path reachable and required at least 59.8 ms of
joint travel from the issued state. The issued anchor also fits when
the body descends 4 mm during the transfer, within the existing
stance height allowance. This retains command continuity. The replay
fixture verifies the planar refusal and the reach and rate fit of the
lowered path to the same overlap.

The live lowered path fit at sample 9133. A missing contact endpoint on
sample 9141 interrupted the initial trial even though L2 and L1 carried
3.25 N and 1.57 N over the interval. Retaining the issued targets on that
sample kept recovery bounded by the original deadline. R2 also needed
explicit stance ownership. A stability hold bit alone was insufficient
when the nominal WAVE phase crossed into swing. Issuing stance through
the phase crossing brought R2 above 1 N at sample 9148, 75 ms into the
transfer.

Measured body-position feedback reached the planned overlap. The R2
alternate had fresh contact and load on consecutive samples. The primary
lost R1 and intermittently R3 as the alternate accepted load. Both
triangles met the measured checks together on one sample, 9213. Release
remained fenced because the next sample did not confirm the pair.

Applying independent plane-seeking corrections to every reserved foot
did not preserve both triangles. The body stayed 5.0 mm outside the
alternate's inset while R3 reached its extension limit at the issued
anchor. R3's physical foot remained 3–4 mm above the plane. Allowing
stationary recovery with the donor still planted, and rebasing an
unreachable normal target toward measured foot XY, also missed overlap,
by 5.6 mm. Treat these as rejected preparation paths.

R2 was already loaded at the WAVE request. Its normal load fell from
1.97 N to below 1 N within 20 ms, before the old tripod had finished
landing. Starting correction after that drop was too late. The only
verified issuing stance triangle had already lost a member, leaving
no certified support for the correction. Reserving half an equal
share of the current measured stance load applies the same correction
while a loaded triangle still exists.

With that earlier reserve, the fitted transfer was 11.73 mm in XY and
4 mm down. The early preparation confirmed primary mask 25 and
alternate mask 44 on two consecutive samples at 47.072 s, with 45 ms
left on the original deadline. The first trial then returned control to
the ordinary phase scheduler. It booked L1 instead of the nominated
L3 departure, and the replay later stopped with 253 of 255 scored
swings clear. The preparation itself is verified on this replay.
It needs to offer the nominated donor and primary to the existing
exchange coordinator, which must still check live stance, reach,
actuator time and a loaded alternate before any release.

Passing the prepared donor and primary directly to the coordinator
booked L3 on the confirming sample at 47.072 s. The booking opens at
47.152 s. At 47.187 s the fitted swing was 185 ms, with a loaded
primary and no rate-qualified alternate. Release correctly deferred.
That replay later stopped after clearing 230 of 235 scored swings.

A replay of the issued joints and measured foot locations separated
the booking from the release failure. At booking, the fixed-foot
paths for R2, L2 and L1 all fit the sampled 200 ms horizon when
started at either anchor. The one-off alignment from issued joints
to their measured anchors cost 12.3 ms, 48.1 ms and 12.3 ms.
After the ordinary controller resumed for the booked interval,
those alignment costs were 35.4 ms, 49.8 ms and 28.3 ms, versus
the 5 ms allowance. R2's issued-to-measured foot error had grown
from 9.1 mm to 42.3 mm, and its fixed issued anchor ran out of
reach after 65 ms. The measured-anchor path ran out of reach
after 140 ms and exceeded the joint rate envelope sooner.
The raw release sample also lacked R2's load. Point contact
confirmation at booking does not forecast the subsequent hold.

Carry the prepared stance trajectory and its actuator reserve
through the booked interval and into the existing release check.
Account for the joint displacement to make that transfer before
authorising a departure. Check the complete swing horizon from
the issued state and the independent measured support geometry.
Use the same load, reach, rate and two-sample rules. The
experiment remains opt-in and the repeated-diagonal route still
fails qualification.

The final build passed six focused CTests. With the experiment
off, the 12,700-sample reference matched the previous physics
checksum and cleared 294 of 294 swings. Artifacts, replay inputs
and the per-foot alignment census are retained under
/mnt/d/hexapod-wsl-recovery/active-runs/wave-early-alternate.FeDfbk.

#### Carry the prepared stance through booking

The booked exchange keeps the prepared stance targets until release or
expiry. The coordinator still owns the donor and the release decision.
At the previous 47.187 s refusal, R2 carried 3.61 N and its
issued-to-measured foot error was 8.3 mm, down from 42.3 mm. The body
had nevertheless drifted 2.15 mm outside the two-triangle overlap.

The booked hold now checks the measured overlap and corrects toward it
while the measured primary still carries load. The correction adds
the distance travelled at the measured planar speed during the
existing actuator response interval as a planning reserve. It retains
the release margins. With rate-limited re-alignment of the alternate,
the geometry needed no further shift at 47.227 s, and every member of
both triangles passed the instantaneous and projected load checks.

The 175 ms trajectory at that sample fits the measured and issued
anchors of all three alternate feet. Their initial alignment to the
measured anchors still requires 6.8 ms on R2, 17.1 ms on L2 and
12.0 ms on L1, above the 5 ms limit. R3 also has only 50 ms of
reach on its issued stance anchor. The raw trace and the frozen
joint/path replay are retained as carry-align-paths.csv in the same
artifact directory.

Fast planar re-alignment of all reserved feet was rejected. By the
scheduled opening it had increased L3's load to 1.83 N, and R3 then
lifted out of its original contact. The retained version makes the
correction over the actuator response interval and lets the exchange
coordinator keep its donor unload target.

The coordinator now fits the booked departure inside the shorter of
the primary and alternate measured support horizons and the issued
joint paths of their combined feet. At 47.152 s the primary forecast
alone offered 550 ms and the donor fitter previously selected 495 ms,
against a shortest candidate of 155 ms. The new shared window is zero
at this sample and all 34 fitted release evaluations. The launch
correctly stays fenced. The matched offline fixture identifies the
alternate's measured margin at time zero as the first bind. Both
issued paths fit the first sampled 200 ms at the opening.

This closes the primary-only bookkeeping gap. Prepare a body position
and trajectory inside the two triangles for the required swing and
touchdown window. The current shortest-shift objective finds a pose
on the overlap boundary. The retained booked hold keeps loading R2
but falls just outside that boundary as the donor unloads. Choose the
body path and departure interval together under the same physical and
measured constraints. An earlier phase, longer booking or relaxed
alignment would leave this margin failure in place.

The opt-in replay still failed qualification with 222 of 223 scored
swings clear. The six focused CTests passed. With the experiment
off, all 12,700 physics samples matched the preceding reference,
including 294 of 294 cleared swings. The booked checks and offline
reconstruction are preserved in carry-common-window-booking-summary.json
and common-window-refusals.csv in the same artifact directory.

#### Plan the full swing and touchdown support interval

The booked hold now takes its planning horizon from the donor fitter's
shortest candidate, touchdown grace and the existing confirmation tick.
The L3 booking requested 235.57 ms. Each proposed translation must keep
the projected centre of mass inside both support polygons over that
interval, and the two sets of issued joints must be able to reach and
follow it. Planning still grants no authority to release.

The time-zero reconstruction exposed a frame mismatch. At 47.152 s,
the alternate lacked 0.86 mm of margin in the gravity plane and
10.25 mm in the tilted body plane. At 47.307 s it had 1.57 mm to spare
in the gravity plane while the old forecast still reported a 6.70 mm
shortfall. The prepared planner and release forecast now test polygons
in the same gravity plane as live contact qualification. Joint reach is
still evaluated in the leg kinematics using the predicted body pose.
The focused test reproduces the two distinct results at measured tilt
and checks that a raising body still fails when its legs run out of
reach.

With gravity projection, 235.57 ms coasting proposals were feasible
from 47.202 s, starting with a 9.02 mm correction. The measured alternate
reached 0.90 mm inside the overlap at best. The full shared window never
qualified. The target had been falling back to the previous boundary
whenever an observation or a fresh corridor fit was missing.

The booked controller now retains the last feasible target across
those gaps. When a coasting corridor is infeasible it can plan a
bounded stop using the actuator response interval. The release checks
continue to forecast from the actual measured twist.

With the retained braking target, the maximum measured alternate
reserve reached 7.24 mm. At 47.272 s, the shared window was 430 ms and
both the instantaneous and projected loads qualified for all five
receiving feet. The available 375 ms swing plus 50 ms touchdown
interval fits both the measured and the issued joint paths. The
required snap from issued joints to the measured anchors still took
5.0 ms on R2, 14.7 ms on L2 and 7.5 ms on L1.

The issued-path variant checks the complete measured and commanded
paths separately. Since release continues the verified issued
anchors, the one-tick alignment bound applies to those commands. The
measured anchors still define the support polygon and must pass reach,
rate, load and consecutive observations. Throughout the owned swing,
an anchor with an invalid or out-of-rate next command cannot certify
support. A stale command anchor cannot substitute for contact evidence.

Receiving support is sampled throughout the eligible booked window,
including samples on which the donor is still loaded. The issued-stance
proof then qualified on consecutive samples, and the WAVE reservation
and vertical fit were ready at 47.287 s. The measured coordinator still
awaited its second fully ready sample. L3 exceeded 1 N again on the next
sample. This is distinct from the earlier missing receiver certificate.

With the prepared receivers certified, the donor preload target now
uses the raw ground plane and aims halfway into the existing 2 mm
near-plane band. This gives the lightly loaded servo a bounded unloading
target during preparation. The donor, swing and support checks still
apply on both release samples.

Commanding an absolute height above the plane still left the physical
toe under load. For example at sample 9257 the issued toe was about
2.1 mm above the estimated ground while the observed gap was −0.12 mm.
The measured unloading correction now starts at the last issued
joints and applies only reachable, rate-bounded steps.

When the predicted limiting receiver changed from R1 to R3, the
alternate still excluded both. The old continuity check nevertheless
cleared the certificate and withdrew the donor target by 2.7 mm.
Continuity for an issued reservation now follows the same observed
triangle on consecutive samples. Each sample independently proves
that this triangle excludes the current limiting foot.

L3 was released and committed at 47.322 s with a 325 ms swing and a
50 ms loaded touchdown window. At 47.377 s, loss of the primary
receiver's endpoint moved ownership from mask 25 to the freshly
confirmed mask 44. The old ordinary stance guard interrupted the
staged departure at 47.392 s. L3 was still inside its planned 125 ms
ascent window and its normal load was 0.20 N. This led to a recovery
frame in the replay and the WALK trace could not be scored. The
simulator completed the route.

During a prepared staged ascent the executor's fresh, observed
receiving support can sustain an unloaded donor through an early
contact report. It must still obey the original ascent cutoff,
load limit and the recovery governor. The existing bounded interval
bridge cannot override this ordinary stance guard.

The ascent trial exercised the same release and held ownership for the
full 325 ms. Measured support switched between masks 25 and 44 and used
one interval continuation. L3 ended as missed_lift. This moves the
remaining failure from preparation and support ownership to physical
clearance during the swing.

The flight forecast predicted a 9.07 mm peak. The measured toe was only
0.60 mm above the plane at the 125 ms horizontal cutoff and reached
1.24 mm at best, short of the existing 2 mm requirement. At the cutoff
the previously issued toe target was 15.43 mm above the plane. The
normal tracking error was 14.82 mm and measured body height had already
fallen 4.30 mm. By the end of the owned swing the chassis had fallen
9.22 mm from release. The funded support interval and the commanded
rise alone therefore cannot serve as lift proof.

The next plant check should replay the same joint and body references
under the issued-stance reservation. Separate load and actuator
tracking from the body-motion error in the flight forecast. Preserve
the prepared body reference and normal effort through the swing, then
check the measured clearance and loaded return with the existing
limits. Increasing the clearance timing or reducing the proof
threshold would leave the observed tracking error in place.

Six focused CTests passed. The simulation-only route still failed
qualification with 223 of 226 scored swings clear. With the experiment
off, all 12,700 physics samples matched the previous checksum with
294 of 294 swings clear. The frame comparison, joint tracking and
flight traces are retained in stage-gravity-comparison.csv,
brake-alignment.csv and corridor-ascent-tracking.csv under the same
artifact directory.

### L3 departure tracking with the issued stance

In the repeated diagonal route, the release begins with 0.83 N on L3
and the last issued toe about 1.93 mm above the plane. At the next
5 ms observation the donor load is already 2.15 N. A valid unloaded
release sample does not predict the load through departure.

Replaying the emitted joint commands through the same free-joint model
used by the swing predictor gives 6.03 mm of clearance at the 125 ms
cutoff if the body coasts from release. Substituting the measured body
pose gives 4.06 mm. The collision geometry measured 0.60 mm. The body
motion accounts for 1.97 mm of the replay gap. The remaining 3.46 mm
is the difference between the free-joint response and the articulated
plant at the measured pose. The replay alone cannot establish whether
contact, torque saturation, or both caused that difference.

Restoring the release leg extension by lowering all issued stance
anchors together reduced the body drop at 45 ms from 1.46 mm to
1.20 mm. It ended the swing at 50 ms with no verified receiving triangle.
At that sample R2 and R1 dropped from 2.02 and 1.96 N in the reference
to 0.85 and 0.93 N, leaving mask 41. Keep the existing contact proof.
A single height correction across the stance does not preserve how
load is distributed among the receivers.

The next trial reached the same apex sooner using the existing
rate-feasible apex hold. The swing, horizontal cutoff and landing
deadlines stayed fixed. This trial stopped at 50 ms with the receiver
loads still above 1 N. L3 itself reloaded to 1.08 N and the ordinary
stance guard interrupted the ascent. The forecast peak rose from
9.07 mm to 9.37 mm, but that improvement did not sustain unloading.

Starting the vertical path at the full issued toe position removed the
planned 0.31 mm rebase in XY. L3 nevertheless reached the same guard
at 50 ms, with 1.08 N on the donor. Both this trial and the earlier
apex trial changed the first 50 ms of commands without producing
sustained unloading. Those two changes and the common height offset
were reverted. Keep the shared support reservation from the preceding
checkpoint.

The scoped simulator actuator trace matches the 50 surrounding raw
physics frames in the uninstrumented run. No L3 actuator saturated in
the first 170 ms. The peak applied torque was 5.6% of the available
envelope, on the femur. At the cutoff that joint was 0.233 rad from
its target and the tibia was 0.182 rad from its target. Increasing
the torque ceiling would not address the measured lag. The trace
marks 25 of the first 33 substeps as load bearing. An independent
logging interleave outside this window prevented scoring the full
instrumented route, so use this capture for the local torque census.

A final trial kept the prepared vertical command and waited for
observed separation before starting the free-flight fit. The 47.347 s
sample had no endpoint and a positive gap of 0.006 mm with 0.40 N
averaged over the interval. The next sample was back on the plane.
At 47.362 s the reserved alternate also lost R2 and its consecutive
support proof. No flight was committed. This trial cleared 222 of
225 scored swings and failed the route. It confirms that waiting
for separation is only viable if the receiver proof and donor
clearance can coexist through the transition.

The next controller experiment should use the release normal-load
distribution and support-plane moment arms as the stance reference.
Test whether a rate-bounded redistribution through the issued
receiver anchors can maintain both the body pose and at least one
measured triangle across two detached donor samples. Score the
donor's actual normal progress from the last issued target before
running the airborne fit. Keep the 125 ms reference cutoff, the
existing clearance and loaded-return proofs, and the original
reservation deadline as comparison points. The data supports
changing the handling of ground contact and joint tracking in
preparation before another open-loop profile or torque-cap change.

Raw results and patches are in ascent-height, ascent-earlier,
ascent-join and ascent-observed under the existing
wave-early-alternate.FeDfbk artifact directory. The matched
ascent-capacity capture and ascent-free-plant-replay.csv contain
the local actuator and body-motion breakdown.

An offline normal-force allocation on the height trial's failed
sample confirms there is room to correct the distribution. Using
the five reserved feet and moment arms about the chassis, matching
the release vertical force and roll/pitch moments admits loads of
3.40, 1.53, 3.14, 2.23 and 3.25 N on R3, R2, L2, R1 and L1.
The sampled R2 and R1 loads were 0.85 and 0.93 N. This is a force
target for a future closed-loop stance command. Both weak receivers
had lost their actual contact endpoints, so the allocation grants
no support authority. See ascent-wrench-probe.txt for the computed
load distribution and wrench residual.

All six focused CTests passed after the experimental changes were
removed. With the experiment off, the repeated diagonal route
cleared 294 of 294 swings. All 12,700 physics samples matched the
preceding checkpoint's checksum and solver-status counts.

### Measured normal-wrench feedback during prepared departure

The simulation-only `--wave-stance-load-feedback` variant captures the
receiver wrench when the prepared triangles first qualify. It solves a
small constrained least-change allocation for total vertical force and
roll/pitch moments, with the existing 1 N load floor. Targets remain
separate from support evidence. Fresh measured normal impulse drives a
vertical correction from the last issued commands. Each correction must
pass the existing IK and joint-rate checks.

Wrench feedback by itself cleared 222 of 224 scored swings and never
committed the named L3 departure. Its issued donor gap climbed to
5.82 mm during preparation. When R3 briefly lost its contact endpoint,
the ordinary fallback withdrew the request to 4.33 mm in one tick and
2.91 mm in the next. The physical toe was still within 0.04 mm of the
plane. Losing the certificate now stops additional rise while returning
toward the stance height from the last issued joints.

With that handback, two consecutive raw samples showed separation
of 0.097 and 0.084 mm, without endpoint contact and with interval loads
of 0.95 and 0 N. Both receiving triangles were measured on both
samples. L3 committed at 47.332 s, using a 315 ms flight and 50 ms
loaded return inside the same absolute deadline.

On the first owned tick, both R3 and R2 lost their endpoint contact.
They still carried 1.52 and 1.64 N over the interval and their toes
were within 0.03 mm of the plane. Both receiving triangles were
therefore missing at the endpoint, while the loaded interval could
still support the outgoing triangle. The prior prepared commit
discarded the measured toe heights needed to use the existing
one-interval bridge on this first tick. The variant now carries those
measurements into the executor from the release proof.

The seeded release bridged the first owned sample. A later rejection
exposed a mismatch between the command and the support check. The
feedback changed the feet's issued heights while the checker still
demanded a return to the frozen release heights in one tick. The
reservation now keeps its world XY anchors at the currently issued
heights. The support check screens that hold, and the allocator
separately screens each correction. Contact, measured load, and
support margin remain required.

L3 then cleared 2.06 and 2.33 mm on the two samples through the
125 ms cutoff and reached 3.94 mm. The body fell 1.44 mm by the
cutoff compared with 4.30 mm in the previous prepared release.
Two loaded touchdown samples passed at 47.567 and 47.572 s.
The replay scorer recorded one verified loaded WAVE landing.
The original clearance and return gates were kept.

The full opt-in route cleared 223 of 225 scored swings and stopped
after L3's verified touchdown. The following L1 exchange had a
65–85 ms available swing budget against about 130 ms of required
travel. Native fusion then rejected unavailable height and velocity
at 47.740 s on the server clock, ending the route. Across the first
tick of ordinary stance handback after L3 landed, the issued R3,
R2 and L2 foot goals moved 5.84, 5.76 and 5.10 mm. The previous
ownership tick moved those goals by at most 0.09 mm. The next
gait check should preserve the last issued receiver commands
through handback and test whether the reach shortfall and fusion
rejection still occur.

All six focused tests passed. The allocator test covers the
minimum-change distribution, a feasible fixed point, a singular
footprint, an infeasible floor, and invalid load. With the opt-in
path disabled the repeated diagonal route cleared 294 of 294
swings and matched the previous checksum over 12,700 samples.
Raw traces and the sample census are in stance-wrench-anchor
and stance-wrench-anchor-census.csv under the campaign directory.

### Return issued receiver stance after L3 touchdown

The opt-in prepared departure now returns its receiving feet to the
ordinary stance controller from their last issued joints. The measured
handoff's booking identifies the completed swing even after the
staging window has been cleared. The return stops on mode or safety
changes and yields to a new swing or reserved stance. Intermediate
commands follow the existing directional joint-rate limit.

Rate limiting alone reduced the first R3 target change from 5.84 to
2.83 mm. At 47.667 s, the forecast support horizon for L1 rose from
260 to 460 ms and the usable swing budget rose from 205 to 405 ms.
L1 still had no qualified alternate receiving triangle. This variant
crossed the estimator's 0.25 m/s operating limit 20 ms later than the
prior replay.

The kept variant also seeds the ordinary horizontal stance latch
from the last issued foot, preserving how much of its stroke has
already been spent. The first R2 and L2 target changes fell from
5.76 and 5.10 mm to 0.61 and 1.05 mm. L3 retained its verified
3.94 mm peak and loaded landing. All five receiver feet finished
the handback within 85 ms. At the previous fault time the raw body
speed stayed below 0.13 m/s in the surrounding samples.

The route now reaches the next TRIPOD segment and scores 231 of 237
swings clear. L1's preceding WAVE release is still missing. The route
then crosses 0.25 m/s at simulation time 48.930 s, 2.195 s later than
the previous stop. Just before that stop the planned TRIPOD stance
was R3/L2/R1 (mask 25), while the measured loaded feet were L3/L2/R1
(mask 26). Net tangential force reached about 4.7 N on the main
axis as speed rose from 0.128 to 0.252 m/s over 50 ms. The estimator
returned a completed result on time and removed height and velocity
from control at its existing speed limit. This next fault needs a
physical support and traction trace across the ordinary TRIPOD
handoff. WAVE still needs the following receiver set to be prepared
while its incoming step has enough reach.

Six focused tests passed. With the experiment off, the reference
route passed with 294 of 294 swings and the same 12,700-sample
physics checksum. The rate-only and re-seeded runs are
stance-wrench-return-owner and stance-wrench-return-seed under the
campaign artifact directory. Their companion census files record
the command changes and following support forecasts.

#### Existing TRIPOD entry rebase with the receiver handback

With the same server binary and the existing TRIPOD loaded-release
rebase option, the route completed all 12,700 physics samples. The
maximum raw planar speed around the previous TRIPOD fault was
0.089 m/s, and the route peak was 0.236 m/s. The option removed
44–90 mm initial horizontal target changes on the screened TRIPOD
departures in that segment. It preserved L3's verified loaded landing.

The combined run cleared 290 of 299 scored swings. Six of its nine
clearance misses were in the first WAVE segment after TRIPOD, and the
other three were around the later WAVE entry. The first WAVE segment
collected 57.1% of commanded travel. The main remaining work is to
prepare L1's following receivers before its swing budget expires and
repeat the measured clearance and touchdown proof on the later WAVE
entry. The opt-in replay is stance-wrench-handback-tripod-rebase.

### Prepare the actual following receiver set at touchdown

The full-route handback replay books L1 on the same tick that L3's
loaded landing is confirmed at 47.572 s. The booking's primary is
L3/L2/R1 (mask 26). Its alternate R2/L2/R1 (mask 28) is already
geometrically feasible and measured. R2 carries 2.17 N at booking,
falls below 1 N during ordinary stance, then reaches zero while L1
waits. A longer nominal swing slot alone cannot preserve that support.

The following-receiver experiment takes its donor and primary from
the actual next booking. It screens the prior handback feet for a
currently loaded alternate and keeps their last issued XY and normal
wrench through preparation. It then uses the prepared departure's
existing measured support, reach and load checks inside that booking.
The alternate gains no authority from the earlier landing.

The first run retained a common receiving horizon above 420 ms at
47.702 s and reestablished consecutive alternate proof at 47.692 s
and 47.742 s. L1 reported positive gap with no endpoint contact and
zero normal load in three samples from 47.742 to 47.752 s. The
vertical path still failed its fit when L1's measured and issued toes
were separated by about 4 mm horizontally. The path starts at measured
XY and must reach it in one control tick from the issued joints. This
is a command continuity issue to resolve at the swing boundary.

Continuing the vertical path from the last issued toe preserves both
the rate envelope and the measured clearance requirement. L1 passed
the vertical fit and the first complete ready sample at 47.742 s.
At 47.747 s it was still detached, while R2's measured load fell
from 2.35 to 1.25 N. The load forecast then dropped below the
existing support floor. The second ready sample did not pass.

Giving normal correction priority over XY kept rate-feasible
commands on R2 during that interval. It moved the qualifying
alternate samples earlier than the measured separation. The
allocation had been following the current load split within the
same total wrench, allowing its R2 target to fall to the 1 N floor.
A bounded wrench does not preserve individual receiver reserve.
The next trial also uses the load distribution measured at
booking as its preferred allocation.

Preserving the booked load split kept R2's request around 2.17 N.
Its measured load still fell to zero at the time the previous trial
had reached separation. This run achieved 69.7% in the first
WAVE segment and stopped at the later WAVE entry when the fused
planar estimate reached 0.252 m/s. It did not add a second landing.

Starting the preload scan before the booking's earliest release was
initially inert. The standby loop still started too late. Opening that
loop exposed a second condition. Before release, the forecast mostly
named R1 as the limiting primary foot, while the already planted
alternate excluded L3. The pre-release scan therefore could not
apply the vertical preparation, even with both triangles bearing
load at that instant. The next comparison uses two fresh measured
receiving samples for the bounded preload before release. The
release screen still requires the alternate to exclude the current
predicted limiter and the donor to be physically separated.

#### Two measured triangles before the L1 release (2026-12-10)

The comparison is `--wave-following-receivers` on the repeated-diagonal
route. The stack is the recorded loaded-release rebase replay
(issued start at 40.735 s, lift-first, entry phase hold, shared
landing, release clock, apex search, and interval continuation) plus
measured handoff, vertical departure, required alternate support,
prepared entry, and stance load feedback. Without the issued-start
stack the same server stops at 39.080 s when fused speed reaches
0.255 m/s, before L1 is booked.

With following receivers off, the route finishes all 12,700 samples.
Peak planar speed is 0.236 m/s and 293 of 302 swings clear. L3 is the
only verified owned landing: commit at 47.332 s, loaded return at
47.647 s. The 45.530–47.345 s WAVE command collects 46.7% of simulated
travel. There is no second owned departure.

With the pair gate on, L3 is unchanged. L1 is booked on the landing
tick at 47.647 s, primary mask 26 and alternate mask 28, release
47.727 s. The support scan does not run until that release instant.
On every sample the measured triangle set is missing at least one of
the two booked masks, so the pair gate certifies nothing. Turning the
gate off in the same binary reproduces the same commit, the same
support loss, and the same 5.287 mm peak. Release still happens
because the predicted limiter becomes L3, which alternate 28 excludes.
L1 has two ready samples, at 47.877 s and 47.882 s.

R2 stays between 2.1 N and 3.5 N from the booking through that
release. It is 2.15 N at 47.647 s. At 48.027 s, 145 ms into the owned
flight, R2's measured load is 0 N and the swing ends `support_lost`.
The release margin was 9.9 mm. L1's toe is still rising and reaches
5.29 mm at 48.042 s. That is not a verified second landing. Physics
still completes 12,700 samples, but swing scoring stops on a missing
WALK trace for leg 0 at sample 9,405, the support-loss sample.

Counting contact and load on the booked feet before the release scan
does certify, on the second sample at 47.657 s. That trial is not
kept. L1 commits at 47.847 s and is interrupted at 47.877 s with a
0.31 mm peak. Fused speed then reaches 0.252 m/s at 54.635 s and the
route stops at sample 10,928.

The open problem is the flight after a qualified release, not another
pre-release certificate. R2 unloads while L1 is still inside the
340 ms slot. The next comparison should keep the booked receiver
loads through that owned flight. Starting the unload before the
existing release scan made the step shorter and interrupted it.

#### Booked receivers through the owned L1 flight (2026-12-10)

The owned flight was still commanding the booked wrench. Load feedback
applies mask 30 through 48.022 s, and R2's target stays near 1.83 N.
At 48.027 s one physics sample reports L3 at 0.936 N and R2 at 0 N.
Both toes are still within 0.04 mm of the plane, and the next sample
loads both feet again. The live triangle uses the raw 1 N gate, so
neither foot enters the one-interval bridge. The swing ends
`support_lost` with L1 at 5.17 mm, still inside the 340 ms slot.

This comparison does not move release or the load allocator. A reserved
foot that remains within 1 mm of the plane stays in the existing
interval bridge when that sample's raw impulse falls through the gate.
Contact and the raw gate still decide the live triangle.

L3's landing is unchanged: commit at 47.332 s, loaded return at
47.647 s, peak clearance 4.36 mm. The same plane credit is used on R2
and R1 during that flight and does not move the landing. L1 still
commits at 47.882 s. The 48.027 s sample keeps support mask 26. L1
lands at 48.222 s in contact and loaded, with peak clearance 5.32 mm,
and the touchdown is verified. R2 is 1.87 N and in contact at that
landing. During the owned flight the only samples under the 1 N gate
for L3 and R2 are that bridged pair.

The route does not finish. Physics stops at sample 10,814 when fused
planar speed reaches 0.268 m/s at 54.065 s. The 29.935 s WAVE segment
still collects 80.8% of commanded travel. The 45.530–47.345 s segment
collects 13.0% (0.012 m of 0.091 m). The 53.500 s WAVE entry collects
no forward travel before the stop (coverage 0.309, simulated progress
-0.10). 257 of 266 scored swings clear. An L2 booking opens on L1's
landing tick and defers. WAVE has already returned to TRIPOD at 48.352 s.

The second owned landing is kept. The next comparison should keep this
bridge and find why the WAVE entry at 53.500 s exceeds the observer
speed limit. Extending the plane band, or unloading before the release
scan, is not the next measurement.

#### Issued horizontal stance at the later WAVE entry (2026-12-10)

The 53.500 s stop is a stance command. Shaped body speed is 0.05 m/s.
At 54.972 s the planted feet are commanded 40–99 mm from their last
issued positions in one sample: L2 99 mm, R1 63 mm, and L1 51 mm.
Measured speed rises from 0.015 m/s to 0.221 m/s over the next 70 ms
as L1 leaves the ground. Fusion then drops velocity at elapsed 54.065 s,
where the raw planar speed is 0.268 m/s. The support-loss route, which
does not keep walking after L1, still has every foot down and the body
near 0.01 m/s at that entry.

The loaded-release rebase now also starts a later WAVE swing at the
issued horizontal foot when the jump exceeds the swing height, and a
planted WAVE foot keeps that issued horizontal command. An active owned
step is left unchanged. L3's landing is unchanged. L1 still verifies.
Its commit moves from 47.882 s to 47.957 s, the peak clearance is
5.07 mm, and it lands at 48.222 s.

The 53.500 s WAVE segment then runs to completion, coverage 0.997, and
collects -6.4% of its 0.091 m command. Speed through that segment peaks
at 0.206 m/s. Fusion stops on the following TRIPOD at elapsed 55.460 s.
Raw planar speed there is 0.253 m/s, shaped speed is still 0.05 m/s, and
the planted commands are again far from the issued feet: R3 112–143 mm
and R2 101–123 mm. 257 of 268 swings clear. The 29.935 s segment remains
80.8%. The 45.530–47.345 s segment collects 19.0%.

Holding every planted TRIPOD foot the same way is not kept. That run
lost the measured TRIPOD return and stopped at elapsed 55.230 s, inside
the 53.500 s WAVE segment, at 0.258 m/s.

The WAVE hold stays. The next comparison should address the TRIPOD
planted-foot jump at 55.460 s without freezing the ordinary TRIPOD
stance commands. The plane-band bridge stays as well.

#### Joint-rate TRIPOD stance after the owned landing (2026-12-10)

The 55.460 s fault opens at the WAVE-to-TRIPOD exchange. The planted
commands are R3 218 mm, R2 157 mm, and then L3 129 mm from the issued
feet. Shaped speed stays near 0.05 m/s. The body accelerates from about
0.05 m/s at 55.320 s to 0.247 m/s at 55.460 s.

The loaded-release rebase now spreads a TRIPOD stance step taller than
the swing across the existing joint-rate budget, one command tick at a
time. A shorter TRIPOD stance command is unchanged. The WAVE
issued-horizontal hold and the plane-band bridge stay.

On the repeated diagonal that run finishes. The server exits 0 after
12700 samples, and the peak planar speed is 0.236 m/s. L3's landing is
unchanged: commit 47.332 s, loaded return 47.647 s, peak 4.36 mm. L1
stays verified at 48.222 s with peak 5.07 mm and the commit at 47.957 s.
The 29.935 s segment remains 80.8%. The 45.530–47.345 s segment remains
19.0%. The 53.500 s WAVE segment collects 81.4% of its 0.091 m command
at coverage 0.997, where the hold alone collected -6.4%. The following
TRIPOD, 55.315–61.500 s, collects 96.6%. 290 of 297 swings clear. At
55.460 s the body is near 0.065 m/s, and the exchange at 55.315 s peaks
at 0.105 m/s. The 218 mm command does not reappear. The path into that
exchange is the earlier slew: the first 100 ms of the 47.345 s TRIPOD
moves L3, R2, L2 and R1 through 78–89 mm steps at a few percent of the
step per tick.

The measured TRIPOD return does not verify. R3 is booked at 48.887 s
with receivers L3, R2 and L1. Its normal load falls from 4.2 N to one
sample at 0.78 N and does not stay at or below 1 N for two consecutive
samples. The 250 ms hold cancels it at 49.137 s. Two of the slewed feet
leave stance while still about 48 mm short of the commanded step.

Limiting only a step beyond 100 mm, then keeping that limit until the
remainder fits inside the swing, is not kept. The measured return
verifies and both landings stay as they are, and the 218 mm and 157 mm
steps are cut to under 8 mm per tick. The body still reaches 0.262 m/s
at elapsed 55.465 s. The 53.500 s segment returns to -6.4%. 257 of 268
swings clear.

The joint-rate limit on every oversized TRIPOD stance step stays. The
next comparison should recover the measured R3 return, two consecutive
samples at or below 1 N inside the existing hold, without giving back
the completed route or issuing those steps in one sample. The plane-band
bridge and the WAVE issued-horizontal hold stay.

#### Measured R3 return inside the joint-rate hold (2026-12-10)

The cancelled return is not a one-sample stance tail. After the joint-rate
steps, the feet stay in stance, and the commands that follow are already
inside the swing height. Capping a remainder that fits the joint budget
at the swing height does not change the route: the same 295 rebase lines,
the same booking, and the same single sample at 0.78 N.

The return books at 48.887 s. The hold-only run, which verifies, books
the same donor one second later at 49.917 s. This booking's receivers
are L3, R2 and L1. The verified booking's receivers are L3, R2 and R1.
R1 is in swing during this hold. For five samples its command is 30–39 mm
from the issued foot, and then the commands fall back inside the swing
height. Donor load chatters through the gate: isolated samples at 0.78 N,
and, with those five swing samples limited, at 0.68 N and 0.00 N. The
next sample is above 1 N each time. The 250 ms hold still cancels at
49.137 s. The verified unload drops through 1 N and stays there on the
next sample.

Limiting those swing samples is not kept. The route still finishes,
peak 0.236 m/s, and both landings stay as they are, but the 53.500 s
segment falls from 81.4% to 76.8% and the return stays cancelled.
292 of 301 swings clear in that run.

The joint-rate TRIPOD stance step stays, with no swing cap added. The
next comparison should make this early booking unload the way the later
one does: two consecutive samples at or below 1 N inside the existing
hold. The receiver set is L3, R2 and L1, and R1 is swinging. Do not give
back the completed route or issue the oversized stance steps in one
sample. The plane-band bridge and the WAVE issued-horizontal hold stay.
