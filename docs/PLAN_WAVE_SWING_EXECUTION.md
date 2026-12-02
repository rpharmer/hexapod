# WAVE swing execution — findings and next changes

Date: 2026-11-19
Status: scored, not kept. `HEXAPOD_WAVE_SWING_EXECUTION` stays default-off.
Evidence: `/var/tmp/hexapod-wave-swing-execution-20261119-06` (finished route)
and `/var/tmp/hexapod-wave-swing-execution-20261119-04` (abort at WAVE onset).
Scenario: `hexapod-server/scenarios/05_long_walk_feasible_health.toml` with the
A19 five flags only.

## Result

The route finishes, and the current controller is still a regression against
the A19 five-flag baseline. Reverse WAVE (30–39 s) clears 38/42 swings above
1 mm (90.5%), against 37/40 (92.5%). Collection is 0.827. Peak planar speed is
0.245 m/s, against about 0.183 m/s on that baseline. One miss is a loaded foot
that never leaves the ground. Server exit is 0. The qualify script still
reports `swing_clearance` because any swing at or under 1 mm fails it,
including swings outside this flag.

Leg index, from the replay names `R3 L3 R2 L2 R1 L1`:

| Index | Name |
| ---: | --- |
| 0 | rear-right (R3) |
| 1 | rear-left (L3) |
| 2 | middle-right (R2) |
| 3 | middle-left (L2) |
| 4 | front-right (R1) |
| 5 | front-left (L1) |

## What the flag actually does

The flag only rewrites WAVE swing tau. The 1 N load test, the three-foot
support test, and `waveSwingMayLift` are computed for a log line and do not
move the foot. `wave_execution_tau_` is stored and never read back. The log
prints tau on the release tick, which is about 0, so it cannot show whether
the lead changed the swing.

The only motion change is an ascent lead, and only when a joint-rate estimate
says the full path is shorter than the slot. That estimate solves inverse
kinematics on a zeroed robot over tau 0 to 1. It does not start from the
joints that were issued, and it does not cover only the time still left. When
the path does not fit, tau stays on the schedule. Those are the swings that
are already missing the apex.

The first cut of this flag aborted the route. Forcing a held foot back into
planned stance set the previous-stance latch, so the delayed-swing release
never fired. Slowing tau by the whole joint-path time plus the servo budget
then left the foot unfinished at the next gait, and planar speed crossed
0.25 m/s at 30.475 s. Run 04 logged no release. Run 06 removed that latch and
that slowdown, and the route completed with the lead described above.

## The nine swings at or under 1 mm

| When | Foot | Peak | What it is |
| --- | --- | ---: | --- |
| 3.085 s | rear-right, rear-left, front-left | −0.21 mm | First TRIPOD step, about 150 ms, still loaded. The flag is not on. |
| 21.080 s | front-right | 0.81 mm | RIPPLE entry. Support margin −13 mm, liftoff not safe. The flag is not on. |
| 32.100 s | rear-right | 0.28 mm | WAVE. Clears only at 175 ms, after 55 ms of stance kinematics and 1.29 N. |
| 34.965 s | front-left | 0.00 mm | WAVE. Phase already 0.40, margin −11 mm, 5.68 N, 115 ms of stance kinematics, never clears. |
| 35.890 s | middle-left | 0.35 mm | WAVE. Load 0.43 N, liftoff allowed, no stance hold, never reaches 1 mm. |
| 38.500 s | middle-left | 0.41 mm | WAVE. Load 0.93 N, liftoff allowed, no stance hold, never reaches 1 mm. |
| 39.165 s | rear-left | 0.30 mm | First TRIPOD step after WAVE. The flag is already off. |

The A19 residuals were rear-left 0.59 mm, front-left after a hold of about
110 ms at about 3.4 N, and middle-left 0.01 mm at about 0.4 N. This run
cleared the rear-left inside 30–39 s and replaced that miss with a new
rear-right graze, a second middle-left graze, and a heavier front-left hold
at 5.68 N.

The two WAVE faults are different. The front-left miss is a late release: the
foot is still carrying the body and the polygon without it is already
negative. The middle-left misses are unloaded. Support allows liftoff, the
Cartesian plan already has the apex, and pre-slew forward kinematics matches
that plan. The per-joint slew and the 80 ms servo lag eat the height.

## Already rejected

Do not use these as the next patch. Each one has a scored failure on this
route:

- Holding the foot in planned stance for the whole stability hold. That
  stopped the delayed-swing release and aborted WAVE at onset.
- Treating boolean contact as loaded. Contact only clears after swing
  kinematics start, so the foot never lifts.
- Requiring the liftoff window for the entire swing. The window is short, and
  requiring it for the whole swing deadlocks the release.
- Adding the servo budget on top of the full-path time. Tau cannot finish
  inside the slot, and the next gait exceeds 0.25 m/s.
- Slowing the shared clock, including the measured-lift clock (37/40 fell to
  24/27).
- Uniform whole-leg slew (16/45, route stopped).
- Leading every WAVE ascent. The November 9 trials raised some toes and then
  stopped the route or left the loaded front-left and the rate-limited
  middle-left misses in place. The spare-time lead in run 06 is the same
  family. It did not stop the route, and it still made the keep-rule count
  worse.

## Keep rule

Promote the flag only when all of these hold on the A19 five-flag route:

- The 60 s route finishes.
- Reverse WAVE (30–39 s) clears at least 37/40 swings above 1 mm.
- No new loaded mid-swing hold.
- Reverse-WAVE collection stays at or above 80.5%.
- Peak planar speed stays under 0.25 m/s.

The qualify script fails if any swing is at or under 1 mm. The 3.085 s
startup triple fails that script even if reverse WAVE is clean. Score those
startup and RIPPLE samples on their own rows. Do not reject a WAVE result
because of the first TRIPOD step.

## Next changes

### 1. Take the lead out

With the lead removed, the flag writes the scheduled tau back unchanged, so
WAVE motion matches the five-flag baseline. Rescore once with the same five
flags and confirm 37/40, collection at or above 80.5%, and peak speed back
near 0.183 m/s. That run is the control. If it does not match, something else
in the flag path is still changing tau, and that has to be found before any
new behavior.

### 2. Wait out a loaded late release without touching the stance latch

This is only for the front-left class of miss. On a WAVE swing whose
delayed-release tau is still 0, if the impulse is known and above 1 N and the
support polygon excluding that leg is negative, hold tau at the previous
value for this leg.

Do not set planned stance. That latch is what stopped the release. Do not
read boolean contact. Do not call the support helper that returns false
whenever the stability-hold bit is set.

Cap the wait at the existing pair-hold budget, on the order of one swing
slot. When the budget expires, start the bezier from the current foot and
let the miss stand. An expired wait must not freeze the shared cadence and
must not hold any other leg.

Score once, against the keep rule above.

### 3. Leave the unloaded grazes on the A19 path

Middle-left at 35.890 s and 38.500 s, and the rear-right graze, are tracking
losses on a command that is already the bezier. Another lead or another slew
scale is the experiment the campaign already rejected. The lift-priority
screen is already one of the five flags, and these residuals are the swings
that screen does not select.

The change that matches the measured split is in
`docs/LOCOMOTION_PIPELINE_REDESIGN.md`: plan the remaining path from the
issued joints, fit it to the slew cap and the 25 rad/s servo, and keep the
next leg's release on the support supervisor. The existing default-off slot
reservation is the place for that work. It stays off in the same run as this
flag. Do that only after the loaded-release wait has its own score.

### 4. Log the wait so the next score can be read

On the first tick of a waited swing, and again when the wait ends or expires,
record leg, load, margin, tau, and whether the budget expired. The current
line cannot separate "held because the polygon was negative" from "released
immediately."

Startup TRIPOD and the RIPPLE entry stay outside this flag.

## Single-owner executor pilot (2026-11-24)

The new simulation-only pilot gives a fitted WAVE replacement one owner from
support-authorized release through observed landing. It starts from the last
issued joints. The nominal gait still proposes lifts and continues to handle
non-fitted steps. A competing new departure can wait while an owned swing
finishes. The contact streaks require fresh samples and reset across sample
gaps. A leg that stayed grounded has its own outcome, separate from landing.
The current joint limits, slew and recovery checks still apply.

Replay both the fixed entry and the flight-gated entry with the same binary.
For the fixed entry at the previously audited 40.735 s start:

```sh
python3 scripts/qualify_gait_handoffs.py --case double-exchange \
  --release-clock --shared-landing --tripod-bounded-return \
  --tripod-travel-audit --tripod-issued-start --tripod-issued-start-at-ms 40735 \
  --tripod-lift-first \
  --tripod-entry-phase-hold --wave-step-executor --wave-slot-audit \
  --keep-traces --output /tmp/hexapod-single-owner
```

Use `--tripod-flight-gated-touchdown` in place of
`--tripod-entry-phase-hold` for the flight-gated entry. Omit
`--wave-step-executor` for the control.

The flag-off replay without the 40.735 s start perturbation cleared 264/264
swings and confirmed both extended returns. Its physics digest matched the
archived baseline. The flag-off replay with that perturbation cleared
266/267. L1 at 45.650 s used 190 ms of a 433 ms fit and cleared 0.564 mm.
The second extended return was absent. The first pilot
accepted a 111 ms fitted window early in the route and reached its landing
timeout. Restricting fitted admissions to WAVE bouts entered from TRIPOD
reached the second exchange. In both entry variants, L1 accepted a 246 ms
slot at 45.990 s, physically cleared about 5 mm and timed out 330 ms after
release. The issued endpoint was about 5 mm above the controller's support
reference late in the step. Near-plane manifold reports flickered, so the
executor kept waiting for two confirmed contact samples. The original
433 ms fit was a separate starting state.

A subsequent pilot kept the same deadline and two-sample touchdown
requirement. After the booked duration, an airborne foot can use the rest
of its 80 ms grace to search down within the existing 14 mm extension
bound. Contact pauses the search. L1 landed at 46.275 s and R1 landed at
47.080 s, both under the original deadlines. Both entry variants finished
the route with 263/264 swings cleared, a missed L3 lift at 47.770 s, and no
second extended return. Peak penetration was 1.66 mm. Earlier non-owned
defer events changed the history before either swing was committed.

Restricting new release holds to periods with an active owner recovered the
original 433 ms L1 case. Ownership lasted 435 ms, through the first 5 ms
tick after the booked end. Peak physical clearance rose from 0.564 to
1.417 mm. Contact was present on 67 of 88 ticks and the executor recorded
`missed_lift` because it never observed two contact-free samples with 2 mm
of clearance. The fixed-entry replay cleared 264/267 swings. R2 and L3
missed while L1 owned the swing, and L1 later missed after the return to
TRIPOD. The flight-gated variant admitted a 157 ms L3 fit at 4.31 N. It
ran for 160 ms and also ended `missed_lift`. That variant cleared 265/267
and fell to 67.3% command progress on one segment. The matched fixed-entry
control reproduced 266/267 and the same physics digest at the previous
build. All three missed the second extended return.

The A19 five-flag replay retained its prior physics digest and issued no
owned step. It still commanded L1 swing at 35.135 s with contact present
and liftoff unsafe. The fitted-step pilot does not yet qualify as a fix for
that release. The release owner must decide before the first lifted command,
including on a nominal path when the fitter supplies no replacement.

The pilot stays default-off. The next change needs a release decision that
uses actual support transfer before booking a leg, and a scheduler that
can reconsider a deferred leg after touchdown. A longer owned clock
preserves the command, but it cannot unload the donor or fit the competing
steps. Reject an exchange if a receiving foot cannot carry the load or
the remaining steps cannot fit. Use the same physical cases to measure
release load, clearance, command progress and both extended returns.

Replay scores and compressed traces are in
`/mnt/d/hexapod-wsl-recovery/handoff-20261114/event-support-reservation-20261117/two-active-exchanges/one-owner-search*-v5`.
The four focused CTests passed, including the bounded search, flight
confirmation, stale sample, and missed-lift cases.

## Measured load transfer at the release decision (2026-11-25)

The archived A19 trace places the release veto at the last planted command.
L1 had already spent 110 ms in scheduled swing with stance kinematics.
At 35.135 s it began issuing swing commands with a 5.27 N normal load and
an unsafe liftoff decision. R1, the opposite front foot, was scheduled in
stance throughout. It was still 1.89 mm above the plane and carried zero
load. Its issued target was about 5.4 mm above its stored support reference.
R1 first carried meaningful load around 35.195 s.

The opt-in screen checks the
support polygon from the measured positions of other planned stance feet
with contact and normal load. Each counted foot uses the existing 1 N load
threshold. Release needs the normal scheduler's authorization, two
consecutive fresh samples with support and an unloaded donor, and at least
the existing servo response budget left in the swing window. A closed
window is recorded as a skip. A fitted swing that already owns execution
keeps its owner.

The first experiment waited on all loaded late releases with either veto.
On the five-flag A19 route, it changed a release at 30.010 s where the
opposite foot was already supporting 4.61 N. The A19 control reproduced its
archived physics digest. The wait-only experiment finished with 268/277
clear swings against 269/278 for the control. Both cleared 36/41 in the
reverse-WAVE section. On the perturbed double exchange, the wait-only
experiment crossed the native observer's speed envelope at 39.360 s and
stopped before the second exchange. That broad wait failed the comparison.

The paired experiment starts only when the nominal release is unsafe and
the opposite foot is a scheduled stance foot with a stored support height
but no contact. It lowers that receiver's stance target to its last
observed support height within the existing 14 mm bound and reach limits.
After the other feet meet the measured support requirement, it can also
remove the donor's stance preload down to zero commanded penetration,
within the same bound. The original observations still decide whether the
donor can start swing.

When the paired correction started at the old release tick, it caught the
exact A19 L1 miss and held the donor. R1 reached the plane by 35.185 s and
carried 1.21 N at 35.205 s. L1 still carried 4.79 N then and skipped at
35.305 s. The A19 run later stopped at 38.465 s when the velocity estimate
crossed the native observer envelope. The perturbed double exchange never
selected this paired case and reproduced its 266/267 control digest.

The follow-up begins preparation as soon as a loaded donor is scheduled
to swing while still using stance kinematics. It first checks whether
adding the opposite foot at its measured XY would supply the missing
support polygon. That hypothetical contact can authorize preparation.
Observed load transfer still authorizes release.

Early preparation started the same A19 exchange at 35.025 s, gaining
110 ms. R1 reached the plane by 35.105 s. L1's load fell from 5.30 N at
35.105 s to 2.07 N at 35.165 s once its commanded preload was removed.
That was still above the release threshold. Early preparation completed
the route with four recorded skips, 31/45 clear reverse-WAVE swings
against 36/41, and 79.6% collection against 80.5%. The exact perturbed
double-exchange digest matched the control again.

Giving the receiver the existing 3 mm stance preload also left the
original L1 step held. It did support one later exchange. At 37.115 s R1
released with 0.055 N remaining on the donor and 110 ms of swing budget
left. It cleared 4.30 mm. The run stopped at 39.085 s when the velocity
estimate crossed the observer limit. The added preload was rejected.

The route-completing early preparation remains opt-in for diagnosis.
The results separate reaching the ground from carrying enough load for
release. They also separate the A19 support failure from the already-safe
433 ms L1 booking in the second exchange. The same correction had no
candidate on that route. The next design should plan a support exchange
before booking a swing. Use a bounded redistribution of the stance
targets, observe that the new support group has taken the load, then
validate the swing from the issued joints and reschedule the next leg.
Score release load and physical clearance alongside command collection,
the observer envelope and both extended returns.

The passive wait, late pair, early pair and preload traces are under
`/var/tmp/hexapod-wave-load-transfer-20261125.AFWyh9`.
The final binary reproduced the early pair, A19 control and perturbed
double-exchange physics digests and passed all four focused tests.

## Coordinated support and swing trial (2026-11-25)

The simulation pilot selects a triangle at the measured toe positions.
For a missing receiving foot it can include that pending contact in the
proposal. It keeps the chosen triangle while preparing the donor. The
three static load shares balance the chassis projection within the
triangle. Measured load deficits guide bounded changes to the stance
targets. A hypothetical contact can justify preparation. Release needs
the chosen feet to be bearing load, the geometric support margin, the
scheduler's permission, and two fresh samples with the donor unloaded.

The pilot checks that the swing can fit before reserving the support
group. At release it fits again from the latest issued joint angles and
the remaining swing time. A valid fit starts the existing
contact-aware executor. An unfit or unconfirmed step leaves the foot
planted through window closure. A competing release is reconsidered
against current measurements after ownership ends while its window is
still open. The replay scorer records release and skip events with the
chosen group alongside owned swing and touchdown results.

To screen the double exchange, use the command above with
`--wave-support-exchange` in place of `--wave-step-executor`.
The A19 comparison uses the archived five-flag setup and enables only
this additional pilot.

The initial build reproduced both control physics digests with the pilot
enabled. It selected no exchange. The double-exchange scorer explicitly
flagged missing exercise. The first admission check assumed the fitted
donor had already been held in stance. The trace showed an ordinary
stance exit on that 433 ms candidate. The follow-up checks those exits
and records both the authority checks and receiving-group proposal.

The authority trace showed that the A19 setup had no issued joint
snapshot. Previously the runtime captured it only for the standalone
fitter. The combined pilot now opts into the same snapshot after a
successful native write. Its measured release requirements are unchanged.
On the double exchange, the first L1 proposal fell 7 µm short of the
required clearance. The pilot now retains the loaded donor
while it searches for a valid measured group within the swing window.

With both admission paths exercised, A19 L1 reached a best load of
1.073 N, down from 2.07 N in the earlier paired experiment. It never
met the 1 N release rule. In double exchange L1 met the donor load rule
on 15 samples during the pending window. Ten also showed more than
1 N on all three selected feet. No swing was committed. The A19 and
double-exchange routes later stopped on the velocity guard at 36.965 s
and 46.005 s, respectively. The next trial starts preparation up to
one existing servo load-response interval before nominal liftoff and
records fit failures when the measured release conditions are met.

Early reservation alone caught a different A19 release at 30.230 s.
It unloaded the donor to 0.176 N. At that point the shortest screened
swing needed 473 ms and only 109 ms remained. A19 crossed the velocity
guard at 31.005 s. The double-exchange trial started its L1 wait 10 ms
earlier and still skipped that step. These results led to the pre-fit
check before the pilot takes over a support group.

With the pre-fit check in place, both routes completed. A19 rejected
every proposal and reproduced the control digest. At the old L1 release
the shortest screened swing was 386 ms with 174 ms remaining. The
double exchange cleared 267/267, including 1.62 mm at the original L1
miss, after the trial changed a nearby stance. It still skipped an
exchange on L3, committed no owned swing, and missed the second
extended return. At the original L1 booking, the fitter stopped on an
unreachable nominal waypoint before checking the alternative waypoints.
The coordinated fitter now continues its search in that case, with
each candidate landing on the observed ground plane.

The final replays reproduced the pre-fit trial physics digests. On A19,
the corrected search needed 424 ms at the start of the L1 exchange with
285 ms available, and 372 ms with 174 ms available at the previous
release tick. The pilot did not reserve that exchange. At the
double-exchange L1 booking no screened waypoint pair reached the ground
within the leg's limits. A separate L3 proposal passed its pre-fit and
later skipped while waiting for load transfer. Neither replay exercised
an owned touchdown or the subsequent deferred release. All four focused
tests passed, including the alternative-fit regression.

Keep this pilot opt-in. The scheduler needs to offer a reachable landing
and a supported swing window together before handing over a stance foot.
The recorded replays are under
`/var/tmp/hexapod-coordinated-wave-20261125-v6`, with intermediate trials
in the sibling v1–v5 directories.

## Schedule from a supported landing window (2026-11-25)

The combined pilot now forecasts how long the selected triangle can stay
planted. It samples the same ground anchors at future body poses and
checks the reach inset, joint reach and support margin. An expected
receiver can appear in that forecast. Actual contact and fresh measured
load are required to release.

The reservation has a wall-clock deadline and includes preparation, the
fitted swing and landing grace. It can keep one donor's window open after
its nominal phase wraps. The scheduler protects the receiving group and
keeps the shared gait clock running. At release the controller forecasts
the support again and refits using the latest issued joints, within the
original deadline. The replay checks each commit against this budget.

The fitter can consider shorter placements along the intended stroke,
with the landing projected onto the observed ground plane. The established
reach, actuator, load and clearance checks still apply.

The first replays finished with the same physics digests as the controls.
They booked no exchanges. At A19's L1 proposal, L2 was already only
2.58 mm from full extension when evaluated from measured toe geometry.
The stance forecast uses the existing 4 mm planning inset. It found no
reserve on the first selected triangle.

The follow-up evaluates alternative receiving triangles by supported wall
time before reserving one. A lightly loaded contact with usable measured
geometry can be included in a proposal. It still has to take load and
pass the existing release checks. A failed reservation keeps its donor
planted until nominal stance resumes if the expiry lands inside nominal
swing.

The alternative-triangle trial reproduced the A19 control at 269/278
and the double-exchange control at 266/267. A19's L1 forecast began
without the required reach inset on L2, and a later triangle was
limited by R3's reach. At the double-exchange L1 proposal, the forecast
lost support margin within the first 20 ms. A nearby L3 proposal
found 180 ms of support. After the existing load-response time,
landing grace and one control tick, it had only 15 ms for swing.
Neither route booked a swing or confirmed the second extended return.

These trials locate the next planning decision before donor preparation.
The scheduler needs to choose a receiving foothold with reserve before
it becomes load-bearing, or change the order so a limiting foot can
replant while the current donor remains in stance. Extending the donor's
clock cannot create reach or support margin at its start.

The 0.14 m replays and controls are under
`/var/tmp/hexapod-scheduled-wave-20261125-v1` and
`/var/tmp/hexapod-scheduled-wave-20261125-v2`. All four focused
tests passed.

### Live reservation check

A diagnostic lowered the body command to 0.12 m only during the second
WAVE bout, preserving the first 45.5 s. The pilot completed two booked
swings and neither crossed its deadline.

| Foot | Release | Landing | Deadline | Peak middle clearance |
| --- | ---: | ---: | ---: | ---: |
| L3 | 45.805 s | 46.020 s | 46.120 s | 4.46 mm |
| R3 | 46.495 s | 46.830 s | 47.060 s | 9.65 mm |

The scheduler deferred L1 during R3's swing and reconsidered it after
touchdown. R3 was then the limiting support foot. The predicted reserve
of 60–100 ms could not cover preparation and landing grace, let alone
swing. L1 remained grounded and its window expired. The route completed
with 264/267 clearance against 266/267 for the matched lower-height
control. Both confirmed one of two extended returns. A
separate diagnostic that lowered the entire route stopped on the velocity
guard before WAVE and provided no reservation evidence.

Candidate landings now need to be evaluated through the next exchange.
When booking an R3 swing that could defer L1, use each candidate R3
touchdown to forecast L1's receiving triangle and travel budget. Carry
the largest following support window among candidates that still fit
R3's own timing and clearance, then verify both landings and L1's
reconsideration in the replay. The current pilot stays opt-in.

The live traces are under
`/var/tmp/hexapod-scheduled-wave-20261125-late-height-probe`.

## Landing placement for the following exchange (2026-11-25)

When a booked swing overlaps a receiving foot's scheduled departure, the
pilot identifies the first such donor. It evaluates each valid landing
at predicted touchdown and measures the longest reachable support
triangle that includes the landing foot and excludes that next donor.
The fitter searches the existing stroke alternatives and a bounded
inward family. A tie keeps the original fit. All ranked candidates must
meet the current swing's joint reach, rate and predicted clearance checks.
The scored following horizon is a forecast. The next release still
requires fresh physical load, a valid support group and its own swing fit.

The replay reports the first-fit and selected horizons, candidate shift,
and next donor alongside the actual release, landing and recheck.

In the first lower-height replay, the ranking selected L1 as R3's
successor. Every candidate had zero predicted support and the physics
digest matched the prior reservation trial. L2 was still landing when
R3 left. A follow-up allows a conditional stance anchor when its issued
and measured joint travel both fit the predicted time to touchdown.
With that conditional receiver, the other viable offers tied the
first fit at the full 660 ms forecast horizon and reproduced the
previous physics digest. R3 actually planted about 40 mm away in XY
from its issued landing point. Ranking by the foot position from the
same free-joint tracking model used to screen swing clearance selected
a different trajectory for the same issued R3 endpoint. The measured
toe at touchdown changed by about 42 mm in body XY. R3 landed on time
and L1 gained a reservation at 46.840 s. Its three supporting feet were
L3, L2 and R1. L1 did not lift before the booked deadline.

A separate calculation from the measured R3 touchdown kept the rest
of the captured posture and velocity fixed. Moving R3's anchor inwards
by 6, 12 and 18 mm gave 200, 360 and 500 ms of forecast support
respectively, compared with 60 ms at the measured anchor. Those are
geometric forecasts from a frozen sample. The live replay is the
check on what the controller can actually plant and support.

The first replay that reserved L1 scored 262/268 clearance against
264/267 for the reservation pilot before landing ranking. It still
confirmed only the first extended return. L1's nominal phase wrapped
20 ms after its reservation began, starting a new stance target 97 mm
away in body XY while L1 was still holding the same foothold.
The executor also reported a skip at that phase wrap even though the
reservation was still pending. Later in preparation, L3 lost load
while R3 gained it. Once the donor unloaded, the booked support
triangle no longer had three loaded feet.

A trial allowed a substitute triangle from the currently loaded feet
before release and restarted the two-sample confirmation on a change.
It switched R3's triangle earlier in the chain and gave R3 a 485 ms
swing instead of 335 ms. L1's nominal window closed before R3 landed.
The run ended at the existing native fusion speed limit at 48.685 s
after a later L3 swing missed lift. The trial was reverted. Its replay
and the replay with the same substitution plus stance continuity are
under `/var/tmp/hexapod-following-landing-20261125-v4` and
`/var/tmp/hexapod-following-landing-20261125-v5`.

Keeping the booked donor on its existing stance target through phase
wrap reduced L1's target jump from 97.0 mm to 0.56 mm and removed the
premature skip report. The donor measured 0.31 N at its earliest booked
release. By that point the live reach forecast gave the triangle only
20 ms, with L3 as the limiting foot. The reservation expired without a
release. The route finished with 261/268 clearance, 1.62 mm peak
penetration and no runtime stop. This isolates a support reach problem
after load transfer. The 0.14 m A19 and fixed double-exchange repeats
retained their previous physics digests and booked no swings.

During L1's 80 ms preparation, the limiting L3 sphere moved about
0.13 mm in world XY. Chassis yaw rate changed from +0.19 to
−0.38 rad/s and the fore-aft component of chassis velocity reversed.
R3's sphere moved about 18 mm in world XY during the same interval.
The forecast should be scored against this changing body motion and
support geometry, even when the limiting foot itself stays planted.

An offline comparison used the simulator chassis velocity at booking
as a constant-twist projection and compared it with holding the booked
pose. The endpoints were the actual release or, for L1, its first
eligible release tick. Yaw displacement was integrated from the
simulator's world-vertical angular velocity.

| Donor | Preparation | XY error, held pose / constant twist | Yaw error, held pose / constant twist | Max booked-foot slip |
| --- | ---: | ---: | ---: | ---: |
| L3 | 105 ms | 1.5 / 11.5 mm | 0.004 / 0.044 rad | 0.67 mm |
| R3 | 95 ms | 2.7 / 0.7 mm | 0.022 / 0.007 rad | 0.96 mm |
| L1 | 80 ms | 5.6 / 5.9 mm | 0.019 / 0.034 rad | 0.86 mm |

Both projections had larger XY error than the planning inset for L1.
Constant twist was accurate for R3 and poor for L3, even though both
successfully released. These are chassis errors during preparation.
They do not directly measure the reach error of any one foot.

Offering an earlier touchdown selected a 310 ms R3 swing and landed it
25 ms sooner. L1 booked sooner, but its live support check still did not
release it. That run later reached the native fusion speed limit at
47.680 s. The shorter-slot offer was reverted. Its trace is in
`/var/tmp/hexapod-following-landing-20261125-v7`.

The next forecast test should compare booked and measured reach for the
same support feet at preparation end. Exercise stationary, measured-twist
and commanded-twist body projections on the saved cases, recording the
foot that first loses reserve and whether its anchor stayed fixed. A
runtime comparison should follow only after a projection explains both
the usable R3 transfer and the blocked L1 transfer. A failed forecast
still needs an earlier replant of the limiting foot or a body motion
that creates reach. Extending L1's deadline alone cannot do that.

The lower-height probe is a named diagnostic case. It changes only the
second WAVE event and uses the same scoring as the normal double-exchange
case. Run it from the repository root with the rebuilt binaries and a new
output directory.

```bash
source scripts/lib/pinocchio_env.sh
python3 scripts/qualify_gait_handoffs.py --case double-exchange-low-height \
  --wave-support-exchange --release-clock --shared-landing \
  --tripod-bounded-return --tripod-travel-audit --tripod-issued-start \
  --tripod-issued-start-at-ms 40735 --tripod-lift-first --tripod-entry-phase-hold \
  --wave-slot-audit --keep-traces --output /var/tmp/wave-low-height-replay
```

### Booked triangle reach audit

`python3 scripts/analyze_wave_reach.py CASE_DIR` now reports the exact
booked support triangle, with world-fixed and actual FK reach at
release. For a skipped reservation the comparison uses its first
eligible release tick. All reserves below are measured beyond the
existing 4 mm inset.

| Donor | Limiting booked receiver at check | At booking | Constant-twist prediction | Measured chassis, fixed anchor | Measured foot |
| --- | --- | ---: | ---: | ---: | ---: |
| L3 | R3 | 12.78 mm | 17.50 mm | 12.66 mm | 11.53 mm |
| R3 | R2 | 2.82 mm | 2.89 mm | 2.85 mm | 2.27 mm |
| L1 | L3 | 0.21 mm | 1.22 mm | 0.61 mm | 0.46 mm |

R3 could release with positive reserve on all three receivers. L1's
limiting foot lost just 0.15 mm of reach between the fixed-anchor
calculation and the measured foot at the check. The larger difference
was between the booked twist projection and actual chassis motion.
L3's last measured 0.46 mm still satisfied the point check, but
the reforecast gave only 20 ms for a swing requiring roughly 175 ms
plus landing grace. At that tick R3 was 0.05 mm outside the inset
and carried 0.97 N. R2 was outside too and carried only 0.03 N.

An offline scan held the three L1 receiver anchors fixed and projected
the check-time measured twist for 255 ms. A common 4 mm planar shift
left the worst foot 0.15 mm outside the inset. The best 6 mm shift
left 1.28 mm inside. This was an annulus-only calculation, with the
shift applied up front. It does not show that the plant can make
that shift during preparation.

Releasing L3 first at the same booking tick also has a constraint.
The loaded triangles excluding it both relied on R3 and had only
about 40 ms of projected annulus reach in the offline screen. A
reorder would need an earlier opportunity or different footholds.
Sampling the preceding sequence every 10 ms found at most 180 ms
of annulus reach in an already loaded triangle before R3's release.
The largest value during R3's swing was 220 ms. Both estimates
include neither L3's actual joint travel nor concurrent-foot
constraints. An ordering change at these same footholds does
not provide a usable independent slot.

### Body shift and landing trial

The opt-in trial chose a planar shift for the measured support
triangle during deferred preparation, limited to 6 mm. It checked the
shifted hull, the reach inset and joint reach, then slewed the stance
targets over the original load-response time. The released swing
still needed the same two fresh samples and the unchanged deadline.

At 0.12 m this raised L1's live forecast at its earliest release
from 20 to 260 ms. L1 committed a 170 ms swing at 46.925 s with
0.17 N on the donor, then cleared the ground by about 11 mm. It
was still about 4 mm above ground just before the landing deadline,
timed out at 47.175 s and later hit the fusion speed guard. The
trace is under
`/var/tmp/hexapod-following-landing-20261125-shift-20261125-v1`.

The follow-up brings the command to its landing waypoint as soon as
the rate limits permit and compares candidates by predicted terminal
clearance after applying the existing flight check. The current slot,
actuator limit, landing grace and observed-contact requirement stay
fixed.

Earlier arrival alone advanced the command about 40 ms, with almost
the same measured clearance at the deadline. The landing waypoint
had risen about 7 mm above the ground in world coordinates because
it was still expressed in the body frame at swing release. Applying
the correction for measured chassis height and tilt during descent
reduced the remaining clearance at the deadline to 1.0 mm. The
landing still timed out without contact confirmation.

The next replay starts the existing bounded search at commanded
arrival once there is observed flight and the foot is still clear.
This uses settling time already available inside the booked slot.
The 14 mm depth bound, rate of extension, final deadline and two
fresh contact samples remain part of the check.

Starting the search earlier changed the Cartesian target, but the
issued joint targets remained nearly identical. At 90 ms into L1's
swing, the requested target was 4.5 mm above ground while the
previous issued target was 20.6 mm above. The legacy handoff lift
assist still modified the joint trajectory after the booked swing
had taken ownership. The next trial gives the contact-referenced
swing sole ownership of target shaping for that leg. The
actuator envelope and measured-state safety checks still apply.

The pose trace now includes the governed command twist as a separate
projection in the booked-triangle audit. It predicted −2.57 mm of
reach reserve for L3 at L1's shifted release, compared with +1.27 mm
from measured twist at booking and +1.39 mm from measured joints at
release. The measured shift changed the result. A commanded-twist
projection alone would discard this release candidate.

With sole ownership of the contact-referenced swing, L1 committed at
46.925 s, cleared 2 mm at 46.985 s, and landed at 47.115 s, 65 ms
before its reservation deadline. Peak clearance was 4.53 mm. It
carried 1.61 N at handover and the sphere moved 0.17 mm in XY over
the first 60 ms after contact. L3 and R3 also landed. The named
lower-height replay reproduced this trace bit for bit.

The full route still failed. The second TRIPOD transition selected
R2 at 47.950 s with an existing support margin of about 130 mm. It
had immediate liftoff authority and did not start the held return
sequence that the extended-return gate scores. Later the plant's
planar speed reached about 0.253 m/s and the native estimate stopped
the route at 48.270 s. The run scored 231/235 clearance before the
stop and confirmed only the first extended return. The 0.14 m
comparison reproduced the previous 266/267 trace and exercised no
booked WAVE swing.

A diagnostic kept the second TRIPOD command at 0.12 m, removing the
20 mm height change at the return. L1 still landed on the same tick.
The speed stop persisted at 48.245 s and the second extended return
was still absent. This rules out the commanded height step as a
necessary cause. The next comparison should measure the shaped
translation, yaw and planted-foot command across the second TRIPOD
return and identify the support group giving the body speed gain.
The original route and its speed and extended-return gates are the
qualification case.

Append `--wave-exchange-reach-shift` to the lower-height reproduction
command to exercise the body shift and the contact-referenced swing.
Final opt-in traces for both heights are under
`/var/tmp/wave-reach-shift-owned-20261125`.

### TRIPOD return traction audit

The shaped translation stayed near 0.047 m/s during the second
return's acceleration. The foot planner reached 0.113 m/s of lateral
demand before it, then reduced demand while the chassis kept speeding up.
During the 100 ms before the last usable peak, R3 and R1 contributed
about +0.257 and +0.241 N·s along the measured velocity gain. L1
opposed it by about 0.202 N·s while still in contact. R3's issued
target lagged its measured foot by as much as 50 mm along that direction.

The second return initially gave planted R3 a 101 mm Cartesian target
jump. The first return also had a jump (65 mm). The final actuator
slew still bounded the actual commands. Keeping the second return's yaw
pose at the preceding WAVE angle delayed the speed rejection from
48.270 to 48.890 s, and the feet accelerating the body changed.
The speed failure persisted with the yaw held.

Use `python3 scripts/analyze_wave_reach.py --tripod-returns CASE_DIR`
on the full foothold trace. It reports the peak within each return's
1.9 s reception window and resolves the preceding 100 ms of friction
along the chassis velocity gain. These are contact impulse projections
on the recorded plant, with no inferred solver or servo changes.

The opt-in traction trial unwinds only the horizontal component of a
loaded stance target that drives in the direction of excess measured
speed. It uses the shaped command along the measured travel direction,
with reach projection and the existing joint slew bounded as before.
The trial completed the full route, scoring 261/266 clear swings
with no native fusion speed stop. The second-return peak in the audit
dropped from 0.244 to 0.144 m/s. The three WAVE touchdowns and the
first extended return were unchanged.

The second receiver still missed its selection edge. R2's nominal
departure was at 47.980 s, while L2 was still clear. L2's first fused
contact arrived at 47.985 s. The two-sample confirmation was therefore
unavailable on the single tick when the old receiver selector looked.
The follow-up retains the grounded receiver's request inside the
original selection window while the previous anchor settles, and
carries the elapsed phase as debt. The normal liftoff gate still
decides release once both contact samples arrive.

The follow-up retained R2's request at 47.980 s and selected it at
47.990 s. The live support check authorized an ordinary release,
so the second extended-return gate still scored zero extended
swings. R2 crossed 2 mm of measured clearance at 48.185 s and
peaked at 20.2 mm. All three completed WAVE swings, the first extended return
and the full route survived. The second-return peak was 0.127 m/s,
and command-aligned progress for that TRIPOD bout was 102.4%.
The run scored 261/266 clearance with no held solver samples.
The repeated 0.12 m run matched the physics digest. At 0.14 m the
opt-in replay reproduced the previous 266/267 result and booked
no WAVE swings.

Append `--tripod-return-traction` to the command with
`--wave-exchange-reach-shift` and `--tripod-bounded-return` to test both
changes. Score files and full traces are under
`/var/tmp/hexapod-tripod-return-traction-qualification-20261125`.

### Clearance misses and the normal-height booking

The five original misses in the completed 0.12 m replay had different
physical outcomes. All remain visible in the original traces.

| Scheduled interval | Leg | Evidence |
| --- | --- | --- |
| 45.650–45.835 s | L1 | Swing issued on time. Contact carried load throughout. The fitter expected 449 ms and the blend wrapped to stance after 185 ms. |
| 46.650–46.860 s | L1 | Stance targets throughout the interval. A separate booked swing lifted and landed at 47.115 s. |
| 47.065–47.320 s | L3 | Stance targets throughout, then skip. Rechecks timed out at zero reach on R3. |
| 47.670–47.975 s | R3 | Ordinary TRIPOD swing. The first target jumped about 161 mm. Peak clearance inside the scored middle interval was 0.26 mm. |
| 47.765–47.955 s | R1 | The blended phase wrapped backward from about 0.001 to 0.999 while R1 was planted. The interval had zero middle-phase samples. |

The pilot now preserves a measured plant through a backward wrap. It
retains the same stance through a brief contact flicker and relinquishes
the hold when the natural stance resumes, joint evidence becomes invalid
or the foot is observed clear. The stability check continues to decide
support from the actual observations. The 0.12 m route completed with
264/268 clear swings. R1's backward-wrap miss was gone and all three
booked WAVE steps landed. R3 and both the real and deferred WAVE classes
remain visible under the original scoring.

Reusing the issued-start correction on the ordinary TRIPOD R3 swing
did not restore clearance and was reverted. On the WAVE L1 release, a
diagnostic based on the observed phase advance found a fit for 209 ms
with 5.9 mm predicted clearance. Live execution of that fit disrupted
the following L3 exchange. The shorter fit remains trace-only
(`[wave-blended-slot]`). A safe execution change needs to forecast the
remaining interval through the blend and check the support handoff before
adopting a replacement.

The controlled CTest now drives the same exchange owner through two
returns. On the second, the production support checker sees only two
measured supports if the receiver leaves, so the scheduled support leg
stays planted. Restoring contacts allows a rate-checked extended swing,
which finishes after measured flight and two touchdown samples. Six
physics diagnostic routes with changed second-return timing or a
preceding RIPPLE bout produced no confirmed second extended return.
Four completed without an extended second return, and the two preceding
RIPPLE variants stopped early. The named qualification case still scores
the second return separately.

At 0.14 m the original route reproduced its 266/267 trace with no booked
WAVE swings. At the first L3 proposal at 45.700 s, R3 had 7.77 mm of reach
beyond the planning inset. The loaded R3/L2/R1 triangle forecast 180 ms
of support, leaving only 15 ms after preparation and landing allowance.
The frozen same-footprint calculation gave 220 ms with a 6 mm planar
shift and 360 ms with half the measured twist. Later R3 proposals
already had a receiver outside the inset. The 0.025 m/s diagnostic
cleared 261/261 swings with no booked exchange, and the 0.035 m/s
diagnostic stopped early. Changing the WAVE yaw pose likewise produced
no booking. These runs distinguish reach during the proposed exchange
from basic swing clearance at normal height.

Pausing translation for 180 ms at 45.700 s made two exchanges
bookable at 0.14 m. The first, L3, expired under load. L2 carried
0 N at the planned release and still carried
0 N 50 ms later. When L2 reached about 3 N, R3 had started losing
load. L3 still carried over 5 N at expiry. The planned triangle
never took enough load from the donor during the available interval.
R1 had a feasible path at 47.470 s with 0.89 N
measured load. At the next sample its load returned to 1.57 N, so it
did not meet the two-sample release rule before TRIPOD was requested.
Giving WAVE another 1.4 s let R1 commit at 47.530 s. It reached
8.45 mm of physical clearance, had 36 consecutive samples at or
above 2 mm without manifold contact, and confirmed landing at
47.765 s. The three receiving legs carried the body through release.
The normal-height diagnostic completed with 258/261 clear swings and
zero held samples. The whole route still missed command progress and
skipped other steps. The resumed WAVE segment collected 76.3% of its
commanded translation.

Shifting the pause 30 ms earlier or later still booked L3 without
a completed exchange. Pausing the yaw request too, or reducing
translation to 0.015 or 0.025 m/s instead of pausing, yielded
no bookings. This sensitivity is evidence for planning the receiving
triangle and donor unload from measured state. A timed pause would
apply the same action to different support conditions.

The explicit diagnostic is `--case double-exchange-wave-preparation`
with the same pilot flags as the paired replay. It preserves the
existing clearance and progress scoring. The original qualification
cases are still the screens for promotion. The named replay reproduced
the original physics digest and exchange outcome. Named replay traces
are under `/var/tmp/hexapod-wave-preparation-named-20261125`.

### Load readiness and remaining reach

The booking audit now reports the three measured receiver loads at the
earliest release tick, the minimum donor load, and when the receivers and
donor first met the force rule for two consecutive samples. Invalid or
missing samples break the streak. This measures the force evidence
independently of the scheduler, reach and swing fit. The replay scorer
also reports an incomplete exchange if a booking disappears without a
release or skip. The fit trace includes the selected duration and
predicted clearance for comparison with physical flight.

Three normal-height experiments used the same diagnostic route as the
R1 control. In the control, L2 lost fused contact while its sphere was
within 0.11 mm of the floor. The load controller removed its receiver
preload in those samples and drove only toward the stored ground height.

| Experiment | L3 outcome | Route outcome |
| --- | --- | --- |
| Preserve the bounded receiver load request while FK stays within 2 mm of known ground | Two force-ready samples by 46.085 s. R3 had only 80 ms of predicted support, leaving no swing time after landing grace. | 259/261 clear swings. No owned landing. Both original qualification physics digests matched. |
| Also apply the existing 6 mm reach shift at the first reach-limited booking | Donor unloaded completely, but L2 became the limiting receiver. The longest usable swing budget at the force-ready checks was 55 ms, against a 217 ms screened path at that check. | 260/261 clear swings. No owned landing. Both original qualification physics digests matched. |
| Use the existing traction correction during preparation instead of the early shift | Released at 46.075 s with a 130 ms fit. Measured clearance peaked at 1.74 mm. L3 missed lift. L2 later landed after clearing 2.94 mm. | The diagnostic stopped at 50.245 s on the native velocity guard. At 0.12 m only one of the three previous landings survived. |

All three movement trials were reverted to preserve the reproducible R1
landing and the three lower-height landings. The force-only trial shows
that receiving load can be established soon enough to measure, but the
booking overstates the reach remaining after the body moves during
preparation. In that trial the L3 forecast fell from 380 ms at booking
to 80 ms at force readiness. A frozen-anchor reconstruction put R3's
first crossing of the inset near 100 ms after readiness under the measured
twist and near 130 ms under the actual later pose. Both leave far less
than a 200 ms swing plus landing grace.

The frozen-anchor comparison also tested inward replants at force
readiness. Moving R3 inward by 6 mm extended its measured-twist inset
horizon from 100 to 245 ms, but L2 still limited the triangle at
145 ms. Moving R3 and L2 both inward by 6 mm gave 245 ms, still
short of 200 ms of flight plus landing grace. With both inward by
12 mm, all three remained inside the inset through the 350 ms
comparison window, using either the measured twist or the later
recorded body poses. These are geometric counterfactuals from the same
readiness tick. They leave joint reach, support margin, load, and the
feasibility of the earlier replants to be checked.

Evaluate the whole receiving triangle across preparation and flight
before taking ownership of the scheduled donor. A single R3 replant
would leave another reach limit, so compare a sequence that replenishes
both footholds with retaining the donor until a different loaded
triangle is available. Release still needs current measured support,
two force-ready samples, a rate-feasible swing, and observed lift
and touchdown.

The raw experiments are under `/var/tmp/hexapod-wave-receiver-near-ground-v1-20261125`,
`/var/tmp/hexapod-wave-receiver-near-ground-and-reach-v2-20261125` and
`/var/tmp/hexapod-wave-receiver-traction-v3-20261125`.
The retained diagnostic build reproduced all three control physics
digests and passed the four focused CTests. At R1 release the
235 ms fit predicted 14.51 mm of clearance. The observed peak was
8.45 mm. Those traces are under
`/var/tmp/hexapod-wave-load-audit-retained-20261125`.

### Replant before the second WAVE handoff

R3 and L2 already swing together before the second TRIPOD-to-WAVE
handoff. Their last nominal releases began at 44.995 s. After the
45.500 s handoff, R3 contacted at 45.515 s and L2 at 45.600 s.
This provides an opportunity to test new receiving footholds in
the preceding swing, before either foot needs to support L3.

The diagnostic varied the planar endpoint of that existing swing.
It moved the nominated foot toward its coxa, with the offset entering
through the existing horizontal swing curve. The active window was
44.995–45.655 s. The usual reach, joint-rate and contact gates still
applied. The zero-offset run reproduced the reference digest.

| R3 / L2 commanded inward offset | Prepared 0.14 m replay |
| --- | --- |
| 0 / 0 mm | 258/261 clear. R1 landed at 47.765 s. |
| 12 / 0 mm | 258/258 clear. L3 released at 46.095 s and landed at 46.245 s. |
| 0 / 12 mm | 258/258 clear. No booked landing. |
| 12 / 12 mm | 262/264 clear. No booked landing. |
| 6 / 6 mm or 18 / 18 mm | Stopped on the observer velocity guard after the second WAVE bout. |

The R3-only trial moved its actual ground contact about 11 mm
inward by the L3 booking, and changed L2's foothold by about 3 mm.
L3 showed 22 samples clear of manifold contact and at least 2 mm
above the floor. Its peak was 5.59 mm. The contact-to-contact
horizontal placement was 20.15 mm, including motion before executor
commit. During executor ownership it moved 1.64 mm by the confirmed
landing. The audit records these quantities separately.
The R1 reference step moved 45.40 mm contact-to-contact.

The R3-only trial missed the existing command progress and WAVE-step
gates. It lost the later R1 booking, stopped on the original 0.14 m
route at 47.840 s, and retained just one of three previously confirmed
landings on the 0.12 m route. A 9 mm R3 adjustment produced no owned
landing and a 15 mm adjustment landed L2. This is evidence
that a prior foothold change can make L3 viable. The isolated offset and
the simultaneous two-foot prescription both failed the comparison.
In the paired trial R3 was about 11 mm farther inward than the control
when both feet entered stance. By the L3 booking its advantage was
under 3 mm. The frozen two-anchor calculation misses that change in
the physical footprint during stance. Score measured reach at both
contact and release before choosing another replant.

The preceding flights also exposed a pose-frame discontinuity. On
the 45.500 s tick, the body yaw request steps from +0.20 to −0.30 rad.
The swing plan endpoints remain almost identical. R3's emitted XY
changes by 118 mm and L2's by 100 mm in that tick, close to the
displacement from rotating each previous target by 0.50 rad. R3 is only
15 ms from physical contact. The 100, 200 and 340 ms yaw-request
ramps each removed all clearance misses on the prepared route and
produced no booked landing. The 200 ms ramp also cleared all 267
swings on the original 0.14 m route.

The progress scorer used to split the straight-line progress check
at every yaw-only update. Those 20 ms intervals could never meet
the 90% coverage rule even with every response present. It now keeps
consecutive yaw-only updates in the same translation interval. The
same progress and coverage limits apply, and changing the gait,
translation or body height still starts a new interval. Run
`--case double-exchange-yaw-ramp` with the paired replay flags to
reproduce the 200 ms yaw ramp. This case also requires an owned WAVE
step and two extended returns. With the continuous interval restored,
the second WAVE bout collected 84.7% of commanded translation with
98.8% coverage. The named ramp still misses the booked step and
second extended return gates.

Keeping the prior yaw frame on inherited swing legs reduced the
entry jump on both feet to under 2 mm. R3 then jumped 78 mm at
the handoff into stance. Seeding stance from the measured contact
reduced that jump to 25 mm. Both variants lost the booked WAVE
landings. The anchor variant stopped on the velocity guard on the
prepared route, and produced no booked landing in the low-height
control. The timed replant and inherited-frame patches were reverted.
The yaw-ramp diagnostic and contact-to-contact step audit are retained.

Replant traces are under `/var/tmp/hexapod-wave-replant-v1-20261125`
and `/var/tmp/hexapod-wave-replant-and-yaw-screen-20261125`. The
inherited-frame comparisons are under `/var/tmp/hexapod-wave-inherited-frame-20261125`.
The retained build passed the four focused CTests and reproduced the
physics digests for the ordinary, low-height and prepared controls
and the yaw-ramp diagnostic. These results are under
`/var/tmp/hexapod-wave-replant-retained-20261125`.

### Receiving footholds on the clean yaw-ramp route

The fit trace now carries the exact receiving triangle. The reach
audit joins the first and longest proposals for each donor in a
WAVE bout to the physical contact and clearance samples. It reports
the measured reserve inside the planning inset at touchdown and
again at proposal, the reserve for a fixed touchdown anchor under
the later measured pose, and the actual foot's horizontal movement.
Two clear samples followed by two contact samples establish a
touchdown for this audit.

The clean yaw-ramp route's best L3 proposal was at 45.875 s with
R3, L2 and R1 supporting. R3 had 13.97 mm of reach reserve at its
confirmed touchdown, 8.18 mm at L3's first proposal, and 2.14 mm
at the best proposal. Its foot moved just 0.63 mm from touchdown
to the best proposal. The forecast gave 120 ms of support, less
than the preparation and landing allowance alone. R1's later
proposal was limited to 20 ms by the same R3 stance. L2's best
proposal was limited to 80 ms by L3's next foothold. The early
reach loss was driven primarily by body motion above the plant.

The baseline chassis measured 156.0–161.5 mm during these proposals
against a 140 mm command. The fused height matched the physical
height to within 0.1 mm at L3's first proposal. Lowering just the
body pose by 8 mm in the frozen calculation at 45.875 s extended
R3's inset horizon from 125 to 360 ms. This held velocity, foot
positions and attitude fixed and did not evaluate joint reach or
measured load. The existing slow stance-bleed screen produced no
booked landing on the yaw-ramp route and regressed the low-height
control. It remains off.

| Commanded inward replant, R3 / L2 | Normal-height yaw-ramp result |
| --- | --- |
| 0 / 0 mm | 267/267 clearance. No booking. |
| 12 / 0 mm or 18 / 12 mm | Stopped on the existing observer velocity guard. |
| 18 / 0 mm | 266/267 clearance. No booking. |
| 12 / 12 mm | 264/264 clearance. No booking. |
| 24 / 0 mm | L1 landed after a booked swing. The full route completed with 260/264 clear swings. |

The 24 mm R3 replant gave R3 24.27 mm of reserve at touchdown,
but shifted L3's limiting receiver to L2. The eventual L2 reservation
passed its fit at 46.360 s with L3 only 0.13 mm inside reach. At
measured force readiness 155 ms later, L3 was 0.77 mm outside the
inset. The live reach check therefore correctly refused release.
L1 later landed with 4.83 mm of clearance and 63.66 mm of physical
contact-to-contact travel. Before it committed, the unloaded foot
spent about 225 ms moving within 1.3 mm of the plane. The next screen
tested keeping the pending donor at its last observed world XY
while unloaded.

The unloaded-anchor trial preserved the prepared R1 landing and
reproduced all three low-height landings. On the 24 mm replant
route it prevented the later L1 booking. The replant and anchor
changes were reverted. The retained audit records precommit
travel and clearance and measures the triangle's actual reach
when the force rule first passes.

The two bookings need different responses. When L2 was force-ready,
its measured L3 anchor was already outside the planning inset. When
L1 first became force-ready at 47.110 s, the forecast gave about
180 ms before L2 ran out of reach. Replaying the later measured body
poses with the same anchors kept all three inside their geometric
inset through the 345 ms comparison window. R2 did unload during
that later window, so this establishes geometric reach only. A more
accurate body-motion forecast could make the flight decision earlier
in that case. Holding the captured height fixed in the forecast
extended L2's 185 ms crossing estimate to 265 ms. Holding captured
roll and pitch fixed extended it to 260 ms. Holding only yaw fixed
gave 180 ms. These counterfactuals isolate transient heave and tilt
as the main prediction error in this booking. The L2 booking first
needs more actual reserve at the start of its receiving stance.

Traces are under `/var/tmp/hexapod-yaw-ramp-replant-20261125`,
`/var/tmp/hexapod-yaw-ramp-replant-proposal-trace-20261125` and
`/var/tmp/hexapod-yaw-ramp-height-evidence-20261125`. The unloaded
anchor trial is under `/var/tmp/hexapod-yaw-ramp-unloaded-anchor-20261125`.
The retained build passed the four focused CTests and reproduced all
four reference physics digests. The retained traces and reach audit
are under `/var/tmp/hexapod-yaw-reach-retained-20261125`.

### Upstream body-motion and support preview

The shadow check runs between the existing gait preview and the command
governor, at one servo time constant (40 ms) in native simulation.
It picks the next scheduled departure among observed loaded stance feet
and compares three body paths on the same observed receiving triangle.
The baseline retains the measured twist. The comparison paths settle
toward the requested twist and toward a request with half the planar
translation. Both start at the same measured pose and velocity. The
80 ms settling time uses the existing transfer preparation interval and
is a model hypothesis.

The trace records the limiting leg, the minimum actuator window,
the nominal swing window, and the time until a
receiving leg is itself scheduled to leave. The minimum window covers
preparation, the actuator lower bound, landing allowance, and one
control tick. The execution fitter still supplies a specific swing.
A reduced-motion candidate that fits geometrically can also require
a schedule change to keep its receivers planted.

Use `--wave-motion-shadow --keep-traces` with the paired replay
flags from the repository root. Pass each case directory to
`python3 scripts/analyze_wave_reach.py <case-directory> --rows`.
The audit replays fixed anchors against later measured body poses for
the minimum window. It reports the observed reach and load separately.
The half-speed path is a counterfactual during these runs.

| Replay | Scored geometric windows | Measured-twist agreement | Settling-to-request agreement | Fit only with half translation | Also needs a schedule change |
| --- | ---: | ---: | ---: | ---: | ---: |
| Original 0.14 m | 70 | 68 | 65 | 7 | 4 |
| Prepared 0.14 m | 66 | 61 | 61 | 9 | 4 |
| Yaw ramp 0.14 m | 66 | 65 | 62 | 8 | 4 |
| 0.12 m control | 61 | 57 | 57 | 8 | 4 |

At 45.700 s on the yaw ramp, the upstream preview selected L3 and
the R3/L2/R1 triangle, 20 ms before the first matching BodyController
proposal. It needed 285 ms of support for the minimum window. The
constant measured-twist forecast gave 120 ms, the settling forecast
gave 300 ms, and the subsequent fixed-anchor geometry crossed the
inset after 270 ms. A receiver also lost load after 235 ms. The
settling forecast's extra time would have been an optimistic
authorization in this sample. At 45.740 s the half-translation
candidate forecast 300 ms against a 272 ms minimum with 292 ms of
scheduled stance. That candidate is still an unexecuted prediction.

In total, 16 of the 32 half-translation-only windows also needed a
schedule change. Only 25 of 252 fully observed windows kept all
three receivers loaded for the minimum duration on the unchanged
replay. Across 263 geometric comparisons, the settling model
agreed with the observed classification 245 times and made five
optimistic predictions. The measured-twist forecast agreed 251
times and also made five optimistic predictions. A geometry-only
admission or a replacement of the measured model by settling would
leave an unresolved release risk. Compare a short coordinated
body-motion and stance-timing intervention in simulation, with
the measured release check still active.

The four focused CTests passed. The four routes kept their existing
physics digests and gate outcomes with the shadow enabled. The
yaw ramp still needs a booked WAVE step and a second extended
TRIPOD return. Replays and scores are under
`/var/tmp/hexapod-upstream-wave-motion-shadow-20261125`.

### Live simulation of a bounded upstream slowdown

The first trial halves the planar request before the command governor,
through the existing command shaper. It can start once in the WAVE bout
following TRIPOD, without an existing support reservation. The measured
and full-request forecasts must both miss the actuator window, and the
half-translation forecast must cover it. The trial expires within its
forecast window and ends on loss of receiver contact or control
evidence. The coordinated variant holds any receiving foot whose
scheduled swing overlaps the window. It keeps the nominal phase
visible to the clearance scorer. The existing force, reach and
actuator checks still decide whether the donor can start a swing.

| Replay | Trial result |
| --- | --- |
| Yaw ramp, slowdown only or coordinated | Same physics digest for both. L3 trial ran from 45.740 to 46.040 s with no receiver departure to hold. 264/264 clear, 72.9% translation through the second WAVE bout, and no booked step. |
| Original 0.14 m | No trial activated. Reference digest reproduced. |
| Prepared 0.14 m | R1's landing survived. A later trial began at 48.770 s and ended at the TRIPOD request. 261/264 clear. |
| 0.12 m | A later trial disturbed the sequence after the first landing. Two booked feet landed and R2 missed lift. The observer stopped the run at 47.640 s. |

On the yaw ramp the shaped translation was 23.6 mm/s by 45.780 s,
against 47.2 mm/s in the control. The measured body still reached
212 mm/s at that tick, against 205 mm/s in the control. By 45.940 s
the body slowed to 5 mm/s against 33 mm/s in the control. The best
L3 support forecast rose from 120 to 200 ms, leaving only 35 ms
after preparation and landing allowance. There was no fitted step.
The trial showed that changing the request at the minimum-window
decision arrived too late to prevent the initial body overshoot.

The next comparison begins when halving translation would recover
the full nominal support window. This admits the 45.700 s candidate on
the yaw ramp, 40 ms earlier, with a predicted overlap between the
donor's flight and a receiving leg's scheduled departure.

The nominal-window trial ended before any receiver was held, in
both variants. On the yaw ramp it ran for 415 ms, until the R1
contact flag dropped with its foot 0.15 mm above the floor and
the scheduled phase 0.019 cycles short of liftoff. The route stopped
on the native velocity guard at 48.340 s. On the original route it
ended after 120 ms when R3's contact flag dropped with 0.04 mm of
clearance. The route completed 267/267 clear with 69.2% collection
in the second WAVE bout and no booked step. The nominal-window
low-height run stopped before any trial activation on a native
observation deadline, so that run did not measure the intervention.

The follow-up maintains the stance target while a receiver remains
within the existing 2 mm flight clearance of its last loaded
height. Loss of a receiver beyond that bound ends the trial. A foot
without current measured contact and load still cannot authorize
the donor's release. A bout with an already active owned step
cannot start a new trial later in the same bout.

The yaw-ramp trial held R1 from 46.145 to 46.175 s. The foot
continued to unload and the controller booked no donor. The route
still stopped at 48.340 s on the velocity guard. The original route
held R1 for 45 ms and stopped on the same guard at 48.400 s. The
prepared route lost its previously confirmed R1 landing. The
low-height control did not activate the trial and reproduced all
three landings and its reference physics digest.

Starting the half-translation request at the gait change gave the
command shaper 272 ms before normal motion resumed. Both normal-height
routes completed with 267/267 clear swings and met the translation
gate. Neither booked a WAVE step or produced a second extended
TRIPOD return. The low-height route lost all three owned landings.
The yaw-ramp speed peak in the first 300 ms dropped from 205 to
182 mm/s. Over the same window the original and low-height peaks
increased from 105 to 122 mm/s and from 111 to 141 mm/s respectively.
The first few hundred milliseconds of physical motion cannot be
represented reliably by scaling the planar request.

All slowdown and receiver-hold trials were reverted. A restored
build passed the four focused CTests and reproduced the yaw-ramp
and low-height reference digests and gate outcomes. The shadow audit
now also counts nominal-window counterfactuals and marks their rows
with `half_planar_nominal_fit`. Both qualifying samples on the
yaw ramp needed a schedule change. At 45.700 s the projected
half-translation horizon was 502 ms and the receiver's planned
stance had only 412 ms remaining. The recorded foot unloaded after
235 ms.

The recorded runs are under `/var/tmp/hexapod-wave-motion-trial-20261126`,
`/var/tmp/hexapod-wave-motion-trial-nominal-20261126`,
`/var/tmp/hexapod-wave-motion-trial-ground-20261126`,
`/var/tmp/hexapod-wave-motion-trial-entry-20261126` and
`/var/tmp/hexapod-wave-motion-restored-20261126`.

### TRIPOD-to-WAVE traction and support acquisition

Run `python3 scripts/analyze_wave_reach.py --wave-entries CASE_DIR`
to join the first 300 ms after each TRIPOD-to-WAVE request. The
report records the first fused and loaded sample per foot, peak
previously issued stance-target error against measured FK, and ground
friction impulse projected onto the chassis velocity change through
the speed peak. It reads the existing traces and takes no part in
control.

The yaw-ramp request arrived at 45.500 s. The foot planner reached
130 mm/s with a shaped request of at most 50 mm/s. Chassis speed
reached 205 mm/s at 45.780 s. L2, inherited from the preceding TRIPOD
swing, met the load and contact checks at 45.670 s and contributed
about +0.267 N·s through the peak. R3 contributed +0.201 N·s,
L3 +0.177 N·s, and R1 opposed the gain by 0.327 N·s. Loaded
stance-target errors reached 44 mm on L2 and 40 mm on L3.
The load acquisition and speed peak overlapped a redistribution
among feet already in stance and feet newly on the ground.
The impulse projections identify contributing feet and do not
isolate which part of their target generation caused that motion.

The opt-in trial reused the bounded loaded-stance traction
correction from the TRIPOD return for the first 300 ms after the
WAVE request. It kept the shaped request, phase, inherited swing
targets and release checks in place. The correction could act only
on a loaded stance foot whose target would drive along an already
excessive measured speed.

| Replay | Entry-traction result |
| --- | --- |
| Yaw ramp 0.14 m | Entry peak dropped from 205 to 136 mm/s. L3 reserved a feasible slot with 4.4 mm predicted clearance. The reservation expired before L3 committed. Scored 266/267 clear. |
| Original 0.14 m | R2 committed and timed out 2.3 mm above the plane. The ensuing recovery interrupted the WALK trace, so the aggregate clearance score is unavailable. |
| Prepared 0.14 m | Entry peak dropped from 105 to 99 mm/s. R1's reference landing was lost. Scored 259/261 clear. |
| 0.12 m | R2 landed. The reference had three confirmed landings. Scored 264/270 clear. |

On the yaw ramp L3 booked at 45.765 s with 320 ms of forecast
support and a fitted 155 ms swing. The first permitted release
check was at 45.845 s. All three receivers had 4.6–4.8 N of
normal load and at least 5.5 mm of measured reach reserve. L3
still carried 1.01 N, above the 1 N unload condition. Three
isolated samples had already fallen below 1 N during preparation.
Two consecutive load-ready samples first arrived at 46.070 s,
with 15 ms remaining through the reservation deadline and before
accounting for the landing allowance. Throughout the 80 ms
preparation, the recorded vertical contact-screen adjustment on
L3 was zero. The current donor correction can only remove
commanded penetration below its observed ground height. The
trace shows no effective preload release from that correction
in this preparation window.

The traction trial was reverted because it lost established
landings. The traces, experiment patch and audit are under
`/var/tmp/hexapod-wave-entry-traction-20261126`. The retained
booking audit now reports preparation load readiness separately
from readiness after the scheduled release, along with the time
remaining at the second qualifying sample.

The next control batch should make load transfer part of transition
preparation. First establish which planted feet can retain reach for a
re-fitted swing and which inherited feet must finish landing. While
those receivers have fresh support, use measured donor load to assess
whether the existing ground-target correction is actually unloading
the foot before the reserved start. If ground-height clamping cannot
do so, compare bounded redistribution onto the receiving feet with a
body trajectory that preserves their reach. Keep the donor in stance
until two fresh samples and the live fit agree. End preparation as
soon as the remaining support window cannot fit the swing and landing
allowance. Use the yaw-ramp reservation as the positive screen and
preserve the prepared and low-height landings as controls.

### Bounded donor preload relief during WAVE preparation

The simulation trial ramped the donor ground target upward by at most
1 mm over the existing 80 ms load-response interval. It used the
current reach projection and acted only on an existing reservation
with measured receiver support. The forecast had to cover the wait
to the scheduled release, the minimum actuator window, and the
landing allowance. The two consecutive force checks and the live
swing fit still controlled release.

The yaw ramp needed the previous entry-traction screen to reproduce
L3's reservation at 45.765 s. With the relief added, the target
adjustment peaked at 0.77 mm. The forecast stopped allowing relief
at 45.835 s, 10 ms before scheduled release. At 45.845 s the three
receivers still carried 4.5–5.1 N each, and L3 carried 1.62 N
versus 1.01 N with entry traction alone. No two consecutive samples
met the unload check during preparation. They first did so at
46.055 s, 15 ms earlier than with entry traction alone and still
only 30 ms from expiry. No live release fit or L3 commit occurred.
The route scored 266/267 clear.

| Relief without entry traction | Result |
| --- | --- |
| Yaw ramp 0.14 m | No reservation activated the relief. The reference digest and 267/267 clearance reproduced. |
| Prepared 0.14 m | R1 still landed at 47.775 s. Clearance increased from 258/261 to 261/264, with three misses in both runs. |
| 0.12 m | All three reference donors landed. A fourth owned step landed during the TRIPOD return, where L2 picked up a clearance miss. Scored 264/269 versus 264/268. |

The booking audit now also records the donor's load at the first
release check and when an observed receiver first loses support after
the group has acquired it. The yaw-ramp group stayed loaded through
the sampled reservation. That distinguishes the donor and forecast
timing miss from a loss of measured receiver contact.

### Preserve reach through the reserved release

The next comparison kept the WAVE entry traction correction active
past 300 ms only while the reservation it reached was pending. The
window still expired normally and the correction stopped at commit
or loss of control evidence.

On the yaw ramp L3 booked at the same tick. With both the carried
traction correction and the 1 mm relief, two preparation samples
first met the force check by 45.835 s. At 45.845 and 45.850 s
the donor measured 0.56 and 0.32 N and both live fits passed.
L3 committed at 45.850 s for 150 ms and landed at 46.045 s,
with 4.7 mm peak clearance and 11.6 mm of measured planar travel
from commit through the outcome. It was the first confirmed owned
landing on this 0.14 m yaw-ramp replay. The full run collected
85.7% of commanded translation during the second WAVE bout and
cleared 267/270 scored swings. The second extended return was absent.

Carrying traction without relief also yielded two consecutive
force-ready samples by 45.850 s. Its second live fit failed:
R3's projected reach held for 200 ms, leaving 115 ms for
the swing. With relief, the support forecast covered the full
235 ms remaining. The load threshold alone would have missed
the difference. The audit now pairs consecutive successful
live fits within each reservation.

The combined screen lost the prepared R1 landing and two of
the three reference donors at 0.12 m. Both the original and
prepared 0.14 m routes committed R2 and timed out at 46.355 s.
The WALK traces were interrupted by recovery, so their aggregate
clearance scores could not be computed.

On the yaw ramp, the next reservation selected L2 at 46.325 s.
By the first release check at 46.405 s the fit had only 115 ms
of swing budget, against a reported 148 ms shortest candidate.
At 46.435 s two consecutive samples met the force check and the
live fit still failed. R2 set the reach limit. Its observed reach
reserve decreased from 2.14 mm at booking to 1.51 mm at the first
release check and 1.30 mm at the first force-ready pair. The first
measured receiver support loss was later, at 46.485 s.

The follow-up allowed the existing reach recentering on the initial
reservation as well as on deferred retries. Its existing geometry
check selected zero shift for L3 and a 6 mm planar shift for L2.
L3 reproduced the same release and landing. L2 then passed consecutive
live checks and committed a 430 ms slot at 46.410 s. At commit,
the fit predicted 3.52 mm of clearance. The foot reached only
0.43 mm of measured clearance and never satisfied the flight proof.
The route scored 265/267 clear and missed the second extended
return. The preparation change opened the release window and
exposed an execution miss after release.

The controller trials were reverted after the clearance and control
regressions. The source patch, retained replays, and force/fit
comparisons are under `/var/tmp/hexapod-wave-donor-load-20261126`.
In the archived pilot, `--wave-donor-relief` selects the 1 mm target.
Use it with `--wave-entry-traction --wave-keep-entry-traction`
for the L3 landing, and add `--wave-preparation-shift` for the L2
release comparison. The retained analysis can read the captures
directly without the pilot patch.
The retained audit records predicted clearance at the successful
live fit alongside the physical flight outcome. L2 shed its initial
contact after 40 ms. Its issued Cartesian target had risen about
6.5 mm by 50 ms and was already descending at the physical
clearance peak at 65 ms. By that peak the foot had risen 1.12 mm
relative to the chassis and the chassis had dropped 0.67 mm.
The combined effect left only 0.43 mm of plane clearance.
The next execution comparison should use a separately feasible
ascent interval that keeps lift available until the measured foot
is clear, with the planned landing deadline still enforced.

### Use spare settling time for lift confirmation

The L2 comparison holds the fitted apex only while the executor
is waiting for two fresh flight-clearance samples. It spends up to
one existing load-response interval (80 ms) from the time between
the fitted arrival and the end of the slot. One control tick is
still reserved after arrival. The descent uses its original rate
profile once clearance is confirmed or the dwell expires. The
booked swing and landing grace still follow the original wall clock.

The replay audit now reports when physical contact first breaks and
when the second consecutive sample of actual clearance is observed.
The distinction matters for the original L2 miss. L2 broke
contact at 40 ms, but reached only 0.43 mm of physical clearance
and about 0.50 mm of estimated clearance. Neither stream met the
2 mm flight check.

With the 80 ms dwell cap, L3 reproduced its 46.045 s landing.
L2 reached 1.91 mm at 165 ms after commit, compared with 0.43 mm
without the dwell. It still missed the flight check. L1 later
landed, and the route scored 264/267 clear. The dwell alone
reproduced the original and prepared 0.14 m control digests.
The 0.12 m control kept all three landings and dropped from
264/268 to 260/268 clear after changing the timing of L1's step.

The second dwell comparison reserves the existing 80 ms
load-response interval after the fitted arrival as settling time.
It also leaves the control tick after arrival. Any time left
within the existing slot becomes the maximum apex hold. Short
slots allocate the full duration to the trajectory and settling.
The executor still begins descent immediately after confirmed
flight when that arrives before the hold expires.

The settling-reserve trial allowed 233 ms of apex hold for L2's
430 ms slot. Physical clearance first exceeded 2 mm on two
consecutive samples by 165 ms after commit. L2 peaked at 3.56 mm
and landed at 46.840 s. L3 kept its original landing. The route
scored 263/264 clear and collected 67.9% of the commanded
translation in that WAVE bout, below the 70% gate. The second
extended TRIPOD return was still absent. The dwell applied
without the archived preparation pilot reproduced all three
control digests, including the prepared R1 landing and the
three low-height landings.

R3's planned departure at 46.615 s was held by the owned L2
step. L2 returned to loaded contact by 46.710 s. Ownership
lasted another 130 ms through the end of the booked slot.
By the time R3 could prepare, its longest remaining receiver
forecast yielded 115 ms of swing budget against a shortest
candidate of about 291 ms. The phase wrapped and R3 was skipped.
The next comparison allows a delayed-ascent step to return its
unused time after commanded arrival and two fresh loaded,
contacting samples. The next step still requires a fresh support
check and a live fit.

The early handoff confirmed L2 at 46.710 s, returning 130 ms
of unused time. L3 and L2 kept their measured clearances. The
second WAVE bout reached 71.6% commanded translation and passed
the progress gate. The whole route scored 265/267 clear, with
R3's deferred WAVE swing and R1's first TRIPOD swing missing
clearance. The second extended return remains open.

R3 still lacked a viable receiving window on the earlier handoff.
Its best live preparation forecast gave 200 ms of support and
35 ms of swing budget against a reported shortest candidate of
301 ms on the same tick. R2 was the limiting receiver at that
tick with 2.20 mm of measured reserve. The L2 release fitter
had scored its landing against L1 as the following departure.
R3 was the first leg actually deferred during L2's ownership.
The lookahead considers only members of the current receiving
triangle, so a departure outside that triangle cannot influence
the selected landing. The replay audit pairs the forecast leg
with the first recorded competing departure. The next allocation
comparison should use the scheduler's next eligible departure
when ranking landings and account for the support reserve at the
expected loaded handoff.

The retained `--wave-ascent-wait` simulation option combines the
settling-reserve dwell and loaded touchdown handoff. Short slots
give their time to ascent, descent, and settling. The earlier
preparation screens remain in the archived pilot because they
regressed the control routes. The full patch, source snapshots,
and replays are under `/var/tmp/hexapod-wave-ascent-20261126`.
In that archived pilot, `--wave-ascent-wait --wave-ascent-settling-reserve
--wave-yield-landed` selects the retained execution behavior.
The retained option on its own reproduced the physics digests,
landing events and gate results of all four reference replays.
All four focused CTests passed, including the new dwell and
loaded-handoff timing checks.

### Evaluate the next scheduled departure at touchdown

The allocator comparison first considers all enabled legs with a
scheduled or deferred departure. It then scores the following
triangle at the later of that departure and the predicted loaded
handoff. The handoff estimate is the earlier of the booked end and
the fitted arrival plus two existing 80 ms actuator-response
intervals. Those intervals allow for flight confirmation and
touchdown settling. This estimate ranks landings in simulation.
Release continues to require fresh contact, load, reach and a live
fit.

| Yaw-ramp comparison | Predicted departure after L2 | L2 follow-on score at release | Forecast handoff after release |
| --- | --- | ---: | ---: |
| Receiving-triangle lookahead | L1 | 0 ms | 430 ms |
| All scheduled legs, booked end | R3 | 660 ms | 430 ms |
| All scheduled legs, loaded handoff | R3 | 660 ms | 272 ms |

All three reproduced the same physics digest. L3 and L2 landed,
R3 was held from 46.615 s and then skipped, and the route scored
265/267 clear with 71.6% WAVE translation. The corrected ordering
and earlier scoring retained the same landing. The forecast
handoff was 28 ms ahead of L2's observed loaded handoff. Both
corrected comparisons still offered 660 ms of projected support
where the later live R3 search found only 200 ms.

At L2 release the chassis was descending at 9.1 mm/s. At its
loaded handoff it was rising at 20.2 mm/s and stood about 5.6 mm
above the position predicted from the release twist. The follow-up
records the winning forecast triangle and replays its fixed
anchors against the measured pose and load. It also checks whether
ranking under a level body-height path avoids assuming that the
initial downward motion persists.

The selected R3 receiving triangle was L2/R2/L1. On the
observed replay L1 first fell below the required load 5 ms after
L2's loaded handoff. Holding the forecast anchors fixed and
applying the measured body poses crossed R2's reach inset after
110 ms. Those are independent checks of actual load and annulus
reach. The live R3 fitter could look at other triangles and
found up to 200 ms. Scoring the selected landing against both
the measured release twist and a level height forecast lowered
the score from 660 to 600 ms. The physics digest was identical.

An optimistic geometry census at the recorded handoff and its
next 75 ms checked all possible donors. It allowed any observed
stance contact into a triangle and ignored joint travel and the
minimum load. No donor offered more than 200 ms in those samples.
In particular, lifting the reach-limited R2 first had no
containing receiving triangle at any of the four sampled ticks.
This weakens the case for a simple leg-order swap on the same
pose and anchors.

Bounding each forecast triangle by its receivers' scheduled
departures reduced the L2-to-R3 forecast to 153 ms. L1 set that
limit. The selected landing and physics digest were still the same.
The corrected scheduler lookahead is useful for identifying the
deficit. The existing landing candidates alone did not resolve it.

At 46.735 s the live R3 triangle L2/R2/R1 had 200 ms of projected
support. The recorded body was rising at 19 mm/s. The geometry
counterfactual kept the same anchors, horizontal velocity and
angular rates and set only vertical velocity to zero. That
extended the annulus and support-hull projection to 560 ms.
Freezing only roll and pitch rates instead gave 100 ms. These
comparisons use a frozen recorded state and establish sensitivity
to upward motion. They do not demonstrate a controller can
produce the counterfactual path or maintain contact load.

For that same triangle, a 466 ms geometric window covers the
reported 301 ms candidate, preparation, landing grace and a bus
tick. Holding the measured horizontal and angular rates fixed
limits the constant upward rate to about 6.5 mm/s. At the
recorded upward rate, the same geometric coverage requires an
initial pose about 5.8 mm lower. R2 also had only 378 ms of
scheduled stance remaining at this tick, so the full window
requires a longer stance allocation or another loaded receiver.

The next control comparison should preserve the receiving support
height through the loaded handoff. Compute the maximum body
height along the planned horizontal and yaw path that keeps the
actual receiving anchors within reach through preparation, swing
and landing grace. Check the resulting ceiling at the body
command stage and re-evaluate it as load transfers. Keep the
actual release and the prospective height constraint separate.
The plan must still preserve the earlier L2 flight and the
70% translation result.

The allocator trials were archived after the physical replay
remained identical. The new replay audit keeps the selected
support triangle and measured body-path comparison available
for the next batch. The patch, controls, source snapshots and
reports are under `/var/tmp/hexapod-wave-following-departure-20261126`.
The restored build passed all four focused CTests and reproduced
the yaw-ramp and low-height reference physics digests and outcomes.

### Body height and receiver stance through the deferred handoff

The simulation comparison starts when the owned contact-referenced
step lands with a deferred departure. It selects receivers from
measured, loaded stance contacts and projects their fixed anchors
using the measured body twist. The required window includes
preparation, the scheduler's nominal swing, a bus tick and landing
grace. The trial compares the current forecast with a body position
up to 6 mm lower and selects the smallest relief that reaches the
improved horizon. The body command approaches that relief over the
existing 80 ms actuator-response interval.

Compare height relief, stance hold and the two together. The stance
hold can delay a selected receiver's scheduled departure while
fresh contact and load remain. The donor still needs the existing
live force and fitted swing checks to release.

The same-binary control reproduced the archived L3/L2 landings
and R3 skip. Stance hold alone reproduced that complete physics
digest. Height relief, both alone and with stance hold, changed
the replay in the same way. It kept L3 and L2's landing times
and increased second-bout translation from 71.6% to 74.9%.
At 46.735 s vertical velocity was 6.6 mm/s versus 19.0 mm/s
in the control. At 46.880 s R2 retained 3.05 mm of reach reserve
versus a 0.14 mm deficit in the control.

R3 reserved L2/R2/R1 at 46.730 s with 400 ms of measured-twist
support forecast and committed at 46.815 s. The initial relief
request was 5.74 mm. Re-evaluation brought the commanded relief
to 1.29 mm by booking. The 230 ms committed plan predicted
4.28 mm of clearance and reached only 0.06 mm. It used 147 ms
for commanded arrival and left no apex time after the 80 ms
settling reserve and bus tick. The landing alignment and route
still had two clearance misses and no second extended return.

R3 carried only 0.13 N at booking with all receivers already
loaded. The next comparison gives that state no fixed
preparation delay. It still requires two fresh valid force
samples and two live fits before release. A separate comparison
lets a deferred swing use its remaining nominal slot for the
apex while retaining the booked landing grace. The commanded
landing still fits inside the original nominal slot.

| Yaw-ramp trial | R3 commit | Maximum apex wait | R3 physical clearance | WAVE translation |
| --- | ---: | ---: | ---: | ---: |
| Height relief | 46.815 s | 0 ms | 0.060 mm | 74.9% |
| Height and immediate confirmation | 46.740 s | 57 ms | 0.181 mm | 72.9% |
| Height and extra apex time | 46.815 s | 78 ms | 0.117 mm | 74.8% |
| Height, immediate confirmation and extra apex time | 46.740 s | 137 ms | 0.181 mm | 74.9% |

All three timing trials preserved the L3 and L2 landings and
scored 263/264 clear. R3 was the remaining clearance miss and
the second extended return was still absent. The largest dwell
increased the time R3 stayed near its commanded apex without
producing meaningful physical clearance.

With height and stance enabled independently of the earlier
preparation pilot, the original and prepared normal-height
controls reproduced their reference digests. The low-height
control kept its three reference landings and started an
extra L3 step at 47.365 s. That step timed out at 47.840 s
during the TRIPOD return. Recovery interrupted the WALK trace.
The height trial therefore needs a better rule for admitting
additional steps as well as an execution fix for R3.

Joint tracking and Pinocchio capacity captures reproduced the
immediate-confirmation and extra-apex trial exactly. At R3's
highest issued foot position, 120 ms after commit, the issued FK
had risen 9.18 mm. The physical toe had risen 0.37 mm and was
only 0.071 mm off the plane. The issued-minus-measured joint
errors were +0.026 rad on the coxa, +0.171 on the femur and
−0.210 on the tibia. Across the first 225 ms the sampled motors
did not saturate. The femur had the largest 95th-percentile
requested torque fraction at 3.9% of its available torque.

Replaying the recorded issued joint sequence through the fitter's
uncoupled servo model predicted 7.01 mm of R3 clearance with a
fixed body and 7.14 mm using the measured body poses. The full
physics replay reached 0.18 mm. The free-joint predictor also
overestimated clearance for the successful L3 and L2 swings.
This rules out the body pose projection as the dominant error
for this R3 ascent. The measured deficit involves leg tracking
under dynamics that the isolated joint model omits.

The next path comparison tests an apex directly above the measured
toe, even with body tilt, before moving toward the landing. Its
joint trajectory still begins at the last issued angles and must
pass the existing reach and directional-rate checks.

The vertical-first comparison preserved both reference landings.
R3 peaked at 0.018 mm with the ordinary load-transfer interval
and 0.016 mm with immediate confirmation and spare apex time.
The latter committed at 46.735 s and offered 72.0% translation
with 263/264 clear. Removing horizontal travel from the planned
first waypoint left the same femur/tibia tracking deficit.

The control changes were archived because R3 still missed lift
and the low-height control regressed. The retained trace adds
measured angles and rates during an owned swing. The replay
audit compares them against the previous issued targets at the
issued height peak. The patch, replays, servo-capacity results
and free-joint comparison are under
`/var/tmp/hexapod-wave-handoff-height-20261126`.

The next fitter comparison should freeze the pre-release
simulator state and replay the exact issued commands with the
existing Pinocchio cutpoint tool. Use that state to compare
joint and foot response across rate-feasible lift candidates
under the same contact and body constraints. A candidate
needs enough physical clearance within the reserved window
and a loaded landing. The work also needs to check admission
of extra deferred steps on the low-height route, where the
added L3 step crossed the gait request and timed out.

The restored controller passed the four focused CTests and
reproduced both reference physics digests. The retained audit
recorded joint tracking for all three unchanged low-height
landings.

### Frozen plant replay of the R3 release

Three captures reproduced the prior yaw-ramp physics digest
`3d24fbcdfacd558a659cc56dcc5a108edcb9f5d2392374011a88ca3254adb02d`.
Each includes the Pinocchio state and warm starts about 30 ms before
release and 720 subsequent substeps with issued targets and observed
state. Matching recorded sole geometry to the live trace aligned
the substeps to 5 ms control frames within 46 nm. The replay reproduced
R3 through its 305 ms slot. The L2 peak agreed within 0.001 mm, although
its later return differed by up to 0.153 mm. L3 diverged near release,
giving a 4.479 mm peak versus 4.652 mm in the recording. Both comparison
legs still cleared the 2 mm threshold in the replay. The full 1.2 s
replays diverge and are unsuitable for scoring later gait behavior.

The replay tool can suppress one sole sphere after restore while
retaining the tibia box, articulated inertia, other contacts and
issued commands. It continues to track the omitted sphere at its
original position. This is an offline diagnostic. The departing R3
sole was already lightly loaded (0.082 N at commit). Removing it
reduced peak clearance from 0.181 mm to −1.004 mm. The foot passed
through the plane in that counterfactual. L2 and L3 still reached
3.087 mm and 4.138 mm with their respective soles omitted. Removing
R3's contact did not restore lift.

Finite differences on the frozen R3 geometry show why raising the
nominal apex alone gave a poor prediction. A positive radian of
femur and tibia motion had local vertical sensitivities of about
88 and 44 mm/rad at release. At 80 ms the measured rates were
+1.35 and −3.42 rad/s, so the two contributions largely cancelled.
The toe's motion depends on the relative timing of both joints
under load, including the body motion during the stroke.

The offline sweep changed only the R3 command after commit and
rejoined the original joint targets by the 305 ms deadline. It
limited each target increment to 0.020 rad per 5 ms. Seven of 27
profiles provided two consecutive 5 ms samples above 2 mm and two
loaded samples before the deadline, using 0.35 N and a 0.3 mm
contact neighborhood for the offline touchdown check. The early
two-joint leads were good candidates for closed-loop trials:

| Peak lift lead per joint | Observed peak clearance | First clear pair starts | Second loaded sample | Endpoint XY change |
| --- | ---: | ---: | ---: | ---: |
| 0.12 rad | 4.471 mm | 90 ms | 280 ms | 1.98 mm |
| 0.18 rad | 7.647 mm | 70 ms | 285 ms | 1.40 mm |

Neither of those two windows had a held sample. Peak link angular
speeds were 4.39 and 4.42 rad/s. The higher 9.553 mm option produced
only one loaded sample by the deadline. The loaded pair is part of
the selection criterion so a higher apex cannot use up the return.
The frozen command replay holds the other legs' commands fixed.
Full-route runs are required to measure the response of the controller
and the resulting foothold choices.

The low-height route has a second interaction. With the earlier
height/stance changes, the extra L3 had already cleared 4.07 mm
when TRIPOD was requested 155 ms into its slot. The request also
raised commanded height from 0.12 to 0.14 m and changed direction
and yaw. The chassis rose from 130.64 to 151.91 mm by the planned
end. L3 was still 11.16 mm clear then and 3.02 mm clear when the
landing grace expired. The release can succeed while the return
loses its original body-motion budget.

Captures, the archived controller builds, traces and sweep reports
are under `/var/tmp/hexapod-wave-r3-cutpoint-20261126`.

### Live trials of the R3 lift and height during gait transfer

The controller prototype advanced femur and tibia toward lift in
the first part of the already booked swing. It took the sign from
the local world-up foot sensitivity and continued through the
ordinary reach and servo rate checks. The deferred-release condition
must be saved at commit. The gait clears its deferred bit once the
executor owns the swing, so querying that bit during flight left the
first prototype's yaw-ramp output unchanged.

| Yaw-ramp controller | R3 | WAVE translation | Whole-route clearance | Remaining problem |
| --- | --- | ---: | ---: | --- |
| Archived comparison | 0.181 mm, missed lift | 74.9% | 263/264 | R3 and second extended return |
| 0.12 rad lead | Landed in 305 ms | 74.0% | 262/264 | Later R2 missed lift and L3 was skipped |
| 0.18 rad lead | 6.49 mm, landed in 305 ms | 73.7% | 263/264 | First TRIPOD R1 swing and second extended return |

The stronger trial preserved L3 and L2 at their original commit
and touchdown times. R3 first exceeded 2 mm on consecutive frames
starting at 46.830 s, and it carried 2.15 N at its 47.045 s handoff.
The remaining R1 swing began at 47.590 s with 2.63 N on the toe.
The first new target moved about 58 mm sideways relative to the
last issued position in body frame. By the middle of the swing
the command had risen over 40 mm in world height relative to its
initial value, while the sole stayed near the plane and continued
to carry load. The transition selected L3 as anchor and R3 as its
receiver, so the R1 miss was outside that protected pair.

For the low-height L3 landing, two command-only comparisons used
the same initial state and the same WAVE commands. Keeping the
0.12 m height request while changing gait, direction and yaw on
schedule let L3 land at 47.760 s, 395 ms after release. Delaying
the entire transition until 47.965 s still timed out, with L3
1.16 mm clear at 47.840 s. This distinguishes the height request
from the gait mode change alone. The shorter scoring segment in
the height-only comparison also exposed a period of slow progress.

A separate controller trial carried the height ceiling from the
owned WAVE swing into TRIPOD until the swing ended. It reproduced
the L3 touchdown at 47.760 s at 0.41 N on the unchanged route.
It scored 78.4% WAVE translation and 106.4% TRIPOD translation.
Five clearance misses remained across the full route, and the
second extended return still lacked confirmation. The lift-lead
and transition-height trials solve the named local symptoms on
their respective routes. Complete route qualification is still open.

The R1 comparison extended the existing issued-pose start to the
second TRIPOD release at 47.590 s. It removed a 63.8 mm initial
Cartesian jump and kept the existing lift-first correction and
servo rate limits. R1 reached 14.04 mm in mid-swing, first cleared
after 75 ms, and spent no middle-swing samples in contact. The
yaw-ramp route reached 264/264 clear swings, 73.7% WAVE translation,
105.2% TRIPOD translation and zero held solver samples.

The sole yaw-ramp gate still failing was the second extended
return. The exchange selected R3 as receiver at 47.785 s. R3
was authorized at release, reached 9.10 mm mid-swing, and had
zero grounded frames with denied liftoff in the 140 ms before
clearance. The extension in this controller needs a receiver
waiting on support for at least 25 ms. The second transfer took
the ordinary swing path, so this run supplies no second extended
return sample. The existing extended-return gate remains required.
An independent challenging handoff should exercise the extended
path while the ordinary path keeps its clearance and progress.

Enabling issued-pose starts on every ordinary TRIPOD swing
failed both scenario controls before the second transition.
The timestamp-specific R1 result gives a positive control for
a narrower policy. A timing-independent trial is restricted
to loaded ordinary departures during the established TRIPOD
reception window and uses the existing measured-load criterion.

### Timing-independent entry and coverage of the extended return

| Replay with loaded entry shaping | Swing clearance | Translation in second WAVE / TRIPOD | Outcome |
| --- | ---: | ---: | --- |
| Yaw ramp, original return | 264/264 | 73.7% / 101.5% | Only the second extended-return gate failed |
| Yaw ramp, 30 ms later | 264/264 | 73.2% / 107.5% | Only the second extended-return gate failed |
| Yaw ramp, 30 ms earlier | 237/237 through stop | 74.5% / incomplete | Native fusion rejected the measured planar speed |
| Low height with the transition-height ceiling | 263/269 | 78.4% / 106.9% | L3 landed; other clearance and return gates still failed |

At the earlier yaw-ramp return, a control with the same binary and
the continuous-entry option off reached 264/264. With entry shaping
on, the raw plant reached 0.251 m/s at 49.015 s. The traction
correction had stopped at 48.945 s because its clock included the
time between the last WAVE landing and the TRIPOD request. Speed
rose from 0.013 to 0.241 m/s over the 70 ms before rejection.
R2 contributed +0.253 N·s in the direction of acceleration over
the preceding 100 ms. Starting the same 1.9 s window at the later
of TRIPOD entry or the inherited landing retained 264/264 clear
swings and zero holds on all three yaw-ramp timings. On the
earlier route, peak speed in the return window dropped to
0.162 m/s and translation reached 74.5% in WAVE and 104.5% in
TRIPOD. The original and later routes kept WAVE translation at
73.7% and 73.2%. The extended-return gate still failed on each
route because the second receiver needed no support hold.

The handoff report now records the observed anchor and receiver,
receiver selection time, number of support holds, and number of
extended reservations. The three yaw-ramp timings each selected an
ordinary receiver and had zero holds or reservations on the second
return. The first return retained one hold, one extension and one
confirmed touchdown in each replay. The low-height route had no
second exchange transition in the trace because the active WAVE
executor repeatedly reset the receiving scheduler. Keep its
observations alive during ownership so that the receiving gait
gets the real transition while the departing step still owns its
trajectory.

Preserving the observation alone selected L2 as the anchor on the
low-height route. Its nominal phase advanced at 47.505 s, but the
WAVE executor had deferred that leg and L3 was the actual owner.
The trial retained L3's touchdown and worsened route clearance to
260/266. The receiving scheduler needs the owning leg and contact
reference from the executor when the transition overlaps a
committed step. It can still infer an ordinary departure when no
executor owns one.

Using the explicit owner selected L3 on the low-height route and
R3 on a yaw-ramp control that requested TRIPOD at 46.990 s,
while R3 still owned its swing. The overlapping yaw-ramp control
kept 264/264 clear, 71.6% WAVE translation and no held samples.
The low-height replay retained L3's 47.760 s touchdown and still
scored 260/266. The owner was correct in both cases. Receiver
selection was still absent. On the low-height route, R3 had
already crossed the planned departure phase before the owner
released. In the overlapping yaw ramp, the owner had already
confirmed flight before TRIPOD began observing it. Both facts
need to survive the handoff.

With the owner's flight confirmation and the pending request
carried through the handoff, the low-height receiver was selected
on L3's loaded completion tick at 47.760 s. That route improved to
264/268 clear, with 78.4% WAVE and 106.1% TRIPOD translation. In
the overlapping yaw ramp, L3 was selected as receiver at 47.200 s.
That route still had 264/264 clear and 71.6% WAVE translation.
Both ran to completion with zero held solver samples. The second
receiver needed no extended support reservation in either route.

The next low-height investigation should distinguish L1's
commanded departure at 45.650 s from the later deferred L1 and
L3 releases. L2 at 47.505 s was already deferred under L3's
ownership and its eventual command arrived with little usable
swing time. The receiving scheduler now preserves the request
and the measured flight evidence. A later batch can use that
information to allocate the remaining lift and landing time
before emitting another release. The current clearance tests
continue to count all four misses.

The yaw and handoff prototypes are archived as
`yaw-continuous-and-clock.patch` and `handoff-owner-and-proof.patch`
in the capture directory. Both patches apply to the controller
source used for this comparison. The restored working controller
passed the four focused CTests. The two retained replay digests
matched the prior yaw-ramp and low-height references. The
diagnostic replay and extended-return reporting are retained in
the worktree. The runtime experiments remain archived pending
qualification.

### Low-height entry and deferred departures

The L1 release capture at 45.650 s reproduced the low-height route
digest. The restored simulation followed the recorded configuration
to a maximum component error of 7.2e-11 at 202 ms, beyond the
185 ms swing interval. L1 was the only commanded WAVE departure
among the first three remaining misses. Its fit used 449 ms. The
first-tick wrap estimate was 209 ms, and the time-varying gait
blend wrapped to stance after 185 ms. L1 was carrying 3.53 N at
release. The loaded geometry had three potential receivers, but
R3 was still scheduled in its preceding swing and could not be
booked as a support. The measured-load receiving margin for the
available schedule was −107 mm.

In the frozen replay, three of 36 rate-bounded lift leads
produced two clear frames above 2 mm and two loaded frames by the
wrap. The best clearance was 6.01 mm, with two loaded frames by
170 ms. The three touchdown positions moved 17–33 mm relative to
the captured trajectory even after rejoining its issued joint
targets. This is enough to matter for the next support exchange.

The live short refit gave L1 only 0.016 mm of clearance and
interrupted the following L3 step. The live lift lead gave L1
3.85 mm of peak clearance, starting 155 ms into the 185 ms slot.
Its middle-swing clearance was 0.57 mm and a later owned step
missed lift. The latter yaw-ramp control still scored 264/264,
while the low-height route regressed to 258/262. The fit must earn
clearance early enough and preserve the next receiving stance.

At the second WAVE request the baseline chassis was still at
152.2 mm. Lowering to 0.12 m while TRIPOD still owned the motion,
300 ms before the request, put it at 132.8 mm at WAVE entry. L1
then cleared 2.49 mm in mid-swing, and the route scored 266/268.
The lower-first route still failed other gates, including progress
coverage in the added 300 ms command segment. Delaying lowering
until after the L1 swing left the first clearance miss and
scored 266/271. A controller trial stages the height change under
the outgoing gait and admits WAVE when the measured drop is
within 3 mm of the request, with a finite 350 ms preparation
window.

On the original command timeline the staged controller retained
TRIPOD for the 350 ms timeout. The measured height of 136.5 mm
was 0.9 mm above its 135.6 mm preparation ceiling. L1's
inherited swing then crossed the gait change with 33.48 mm of
middle clearance. The next L1 interval also cleared. The route
stopped at 48.465 s after the raw planar speed reached 0.256 m/s
on return to TRIPOD. There was no owned WAVE touchdown in that
bout, so the existing touchdown-based admission never started the
traction correction. The follow-up lets an entry that staged
height use the actual TRIPOD transition as its traction reference.
The measured-speed limit and load checks remain the same.

The new qualification audit associates each observed defer with
the next same-leg commit or skip and records its measured end.
The 46.650 s L1 and 47.065 s L3 intervals were fully planted
while waiting. They subsequently committed after 275 and 300 ms,
respectively, and both owned steps landed. The planned-phase
clearance score still counts the original windows. L2's 47.505 s
request reached the new gait with only 63 ms left and no
reservation. Holding that inherited request through the phase
wrap eliminated the late command. L2 cleared during a fresh
TRIPOD cycle. The low-height trial had the same four misses,
scored 261/265, and retained 78.4% WAVE and 98.0% TRIPOD
translation. Its yaw-ramp control kept 264/264.

With traction active from the actual return, the low-height
controller completed the original route at 261/261 clear swings,
75.0% WAVE and 101.6% TRIPOD translation, and zero held samples.
Peak raw speed in the second return fell from 0.256 to 0.191 m/s.
The yaw-ramp replay kept its previous 264/264 digest. The low-height
route still scored `wave_step_not_exercised` and
`double_extended_return`. The new route used ordinary swings in
the WAVE bout and an ordinary second return.

Shifting the WAVE request by 30 ms in either direction kept both
routes running with zero held samples and at least 76.0% WAVE
translation. The early route scored 259/261 and the late route
260/261. R2 was planted throughout its missed window in both
variants. In the early route an R2 fit was booked for a 195 ms
slot, but load transfer never released it before the TRIPOD
request. The late route deferred R2 during L1's owned step.
L1 landed at 47.420 s and R2's nominal phase wrapped 25 ms later.
The remaining fault is in the allocation of receiving support and
time to the queued departure. The nominal low-height route still
needs owned WAVE coverage, and both routes need a confirmed second
extended TRIPOD return.

Captures, scorecards and controller trials are under
`/var/tmp/hexapod-wave-low-height-batch-20261126`. The runtime
prototypes are archived there. The working controller's four
focused CTests passed, and the low-height reference replay
retained its prior digest with the new defer audit enabled.

### Reserve time and support for the next WAVE departure

The following-window trial estimates when the next grounded leg's
nominal swing will end. It reserves the existing preparation, actuator,
and landing allowances for that leg and seeks a shorter incumbent fit
within the remaining time. When the shorter fit is unavailable, the
original fit remains available to the experiment.

| Low-height route | Following-window fit | Result |
| --- | --- | --- |
| 30 ms early | R3 shortened from 490 to 208 ms | 261/261 clear. R3 landed at 46.870 s. Only the second extended-return gate remained. |
| Original timing | No owned swing to shorten | 261/261 clear. The two coverage gates remained. |
| 30 ms late | L1 shortened from 475 to 194 ms | L1 missed lift. The fit predicted 3.49 mm, while measured middle clearance was 0.18 mm. |

Reusing the bounded two-joint lift lead on the shortened fits restored
L1 in the late route. It landed at 47.095 s, 325 ms before the longer
reference step. R2 received a new booking for 209 ms and stayed planted.
The receiving flow started with 5.08 N still on R2 and a negative loaded
margin. Neither the existing preparation shift nor the shift with
bounded donor relief produced a release on this route. The early route
with the lift lead remained at 261/261.

An independent trial kept the deferred request eligible for 80 ms after
a measured loaded touchdown. It retained the original L1 landing and
gave R2 ten fresh preparation checks across the earlier phase wrap.
The first check offered only 120 ms of receiving reach, already short
of the 165 ms reserved for preparation, landing grace, and a bus tick.
The last check offered 20 ms. R2 remained planted. The 80 ms retry
introduced another clearance miss during the subsequent TRIPOD bout,
so the trial is unsuitable as a general phase extension.

R3 limited the first replan check with 1.63 mm of remaining reach.
The single-foot counterfactual reproduced its 120 ms annulus horizon,
with measured vertical motion at +34 mm/s. Holding vertical motion
level or holding planar position fixed each extended that annulus
horizon to at least 660 ms. Removing yaw alone gave 100 ms. These
comparisons hold the recorded foot anchor fixed and cover reach only.
The complete receiving triangle still needs contact, load and joint
checks. The new reach audit reports this evidence for planted misses,
including preparation that began before the missed swing window.

The existing receiving-height preparation was keyed to a ground-tracked
command completing. A trial also starts it on a measured loaded owned
touchdown, so a queued request can receive help even when the preceding
swing used an ordinary landing target.

On the late route that trigger ran at 47.420 s, but every preparation
preview selected zero receivers. R3 was still finishing its landing
at the first check. By the time it had reliable contact, R1's load had
fallen below the receiving-load criterion. The scheduler could see a
triangle for geometric preparation, while the body-height preview
required a triangle already carrying load. The next comparison lets
positive-load stance contacts contribute to the height preview, as
they do in geometric preparation. The actual release still requires
the existing loaded receiving triangle and two fresh fitted samples.

The positive-load preview commanded up to 5.72 mm of height relief
after L1 landed. The measured upward speed fell from about 42 to
6 mm/s before TRIPOD. At an intermediate check the forecast grew
from 100 to 300 ms with the proposed relief, short of the 445 ms
nominal requirement. The receiving triangle later lost eligibility.
R2 stayed planted in both late-route trials, which each scored
260/261. This establishes that lowering can protect some reach and
that the selected contacts must also acquire and retain load.

The yaw ramp scored 266/267 with following-window allocation alone.
The combined allocation and lift lead restored all 264 swings, at
75.4% WAVE translation and zero held samples. The extended-return
coverage gate remained open.

Captures, replay settings and controller trials are under
`/var/tmp/hexapod-wave-following-window-batch-20261126`. The reach
audit reconstructs both the failed replan and the booking made before
the scored swing window. Runtime prototypes are archived in that
directory.

### Preserve unloading while a receiving foot acquires load

After the shortened L1 swing, the late-entry R2 reservation chose
R3, L2 and R1. At the earliest release those feet carried 2.31,
3.93 and 0.975 N. R2 still carried 5.02 N. All three receivers
passed the load check at 47.185 s, and R1 dropped below it on the
next tick. The release trace had no two consecutive ready samples.
The measured reach reserves of the same feet were still 9.9,
11.7 and 28.6 mm at the earliest release. This booking was limited
by load acquisition.

The donor position target revealed a separate discontinuity.
When all receivers carried enough load, the controller eased R2's
target from about 3 mm below ground back to ground. A single
underloaded receiver brought back the deeper target immediately.
The trial retains the ground-level target for one servo response
interval (40 ms) after the last fully loaded sample, provided the
same feet remain booked, observed grounded, and form a valid
support polygon. Release still requires fresh fully loaded support
and a valid fit. Extra donor relief also continues to require
fully loaded support.

The longest consecutive interval with all three receivers loaded
rose from 75 to 105 ms. Grounded but underloaded samples fell
from 21 to 15. R2's load at earliest release fell to 4.40 N,
but its minimum over the window rose from 1.20 to 2.12 N. It
never released. The late route scored 263/264 and the yaw
control kept 264/264. The new audit fields distinguish a brief
load drop on a grounded receiver from loss of its contact.

R1's static target load share at booking was about 37%, or 5.15 N
with the measured donor and receiver load. The force criterion
remains 1 N per receiver. The load budget therefore calls for more
weight on R1 than the proportional depth correction achieved.
A comparison integrates the measured load deficit into the
receiving depth during the same reservation. It uses the existing
touchdown extension bound and stops increasing depth once the
donor unloads.

The receiver depth correction alone brought R2 below 1 N for isolated
samples. With the ground-target latch off, R2 reached zero load for
one 5 ms sample while all three receivers carried 3.97, 3.92 and
2.61 N. The next sample broke the ready streak.

Combining receiver feedback with the existing bounded donor relief
closed the R2 release on the late route. In the smaller trial with
the ground-target latch off, L1 landed at 47.100 s. R2 released at
47.260 s with zero donor load, a fresh fitted slot of 141 ms and valid
receiver support. It landed at 47.455 s with 3.64 N measured load.
The route cleared 261/261 scored swings, collected 78.4% of commanded
WAVE translation and had zero held samples. Adding the ground-target
latch also cleared every scored swing on the late route (264/264).
The early and nominal height routes cleared 261/261 and the yaw
route cleared 264/264 with the smaller trial. The nominal route
still lacked an owned step. The extended-return coverage miss
remained open across those controls.

A separate height trial held the existing receiving height
preparation during a live booking. It cleared 264/264 on the late
route and 261/261 on the early route. The yaw route cleared 267/267
and lost owned-step and support-exchange coverage. The receiver
feedback with bounded donor relief is the better base for isolating
the late L3 handoff.

### Follow a deferred departure through the return to TRIPOD

The remaining late-route skip belongs to L3. Its request was
deferred at 47.420 s while R2 still owned the swing. The ordinary
L3 swing command went out at 47.475 s. The return to TRIPOD
began at 47.520 s and L3 met the two-sample clearance check at
47.585 s. At the 47.700 s skip marker it was still 11 mm clear.
It touched at 47.750 s, and two consecutive loaded samples arrived
at 47.850 s. The reach audit now distinguishes those events for
skips. A moving foot with a late loaded touchdown is a different
failure from a foot that never left the ground.

The transition trace selected no anchor on that return. The
exchange watches the planned WAVE stance-to-swing edge, which
occurred while R2 still blocked L3. The later departure entered
ordinary swing kinematics after that edge had passed. The next
trial records the actual transition out of held stance at command
generation and feeds that observation to the existing handoff.
The physical clearance and contact checks still govern reception.

The first same-binary comparison recorded only departures whose
contact bit was still true at command time. It reproduced the
entire late-route physics trace with the option on and off.
L3's contact bit was false at 47.475 s while raw clearance
was 0.06 mm and the normal impulse represented 1.01 N. L3
had recent manifold contact in the approach to release. The
fused bit alone missed the held foot becoming an ordinary
swing. A second trial accepts the existing measured ground
reference for departure bookkeeping when the foothold is
still within 1 mm of it and the same observation carries
more than 1 N. This does not credit release safety, flight,
or touchdown from that evidence.

The corroborated observation recorded L3 at 47.475 s from
1.0064 N and 0.026 mm above its measured support reference.
The second transition selected L3 as anchor and R3 as receiver.
R3 entered swing at 47.845 s with liftoff already authorized
and no stance hold. By comparison, the first return selected
L2 at 39.365 s while it still had to wait for support. Its
command started at 39.430 s, and R3 then used a fitted extended
return. The late route still has zero extended reservations
on the second return. Its full physics checksum matches the
contact-bit-only comparison, with 261/261 swings clear and
zero held samples.

There are two remaining checks for this route. The deferred
L3 request needs an execution record that survives the gait
boundary and stays pending until measured flight and loaded
touchdown are both resolved. A planned phase wrap currently
reports the skip while the leg is in the air. The extended
return coverage also needs a second naturally blocked
receiver with another supporting foot due to depart while
it waits. R3 was authorized immediately, so forcing a hold
here would manufacture that coverage. Both gates remain
open. The controller candidates are archived, and the reach
audit and campaign record are the durable changes.

### Resolve issued deferred swings from measured flight and touchdown

The simulation trace path now records a deferred WAVE foot when it
actually leaves held stance through ordinary swing kinematics. Its
record survives the nominal phase wrap and WAVE-to-TRIPOD switch.
A recorded departure does not move a joint or grant liftoff. It
requires a measured ground reference and usable joint positions.
Contact at departure can be corroborated by a toe within 1 mm of that
reference and more than 1 N of load. Completion requires two fresh
clear samples followed by two fresh loaded touchdown samples. The
record expires inside the existing 500 ms swing bound plus 80 ms
landing grace. Stale observations, lost eligibility and overlapping
departure requests close it as interrupted.

The qualifier matches the defer, ordinary command, and terminal
record by leg and command tick. It checks the emitted swing's
authorization and verifies clearance and load again in the independent
simulator trace. Real skips, timeouts and interrupted departures still
fail. A deferred ordinary swing does not satisfy the separate
requirement for an owned WAVE step.

The late height case recorded L3's 47.420 s deferral, 47.475 s
ordinary command, and 47.850 s loaded touchdown. Its physics
checksum was identical to the previous replay. It cleared 261/261
swings and the WAVE-step gate, leaving only
`double_extended_return`. The early-height and yaw controls
cleared 261/261 and 264/264 and had the same remaining coverage gate.
A later 48.850 s cut observed an ordinary command for L3 but
never confirmed flight. It reported `missed_lift` at 48.060 s and
still failed the WAVE-step gate.

The first and second receiver selections in the late height case
have substantially different support geometry. At 39.365 s, L2
was blocked with a −9.47 mm liftoff margin and the next support
foot needed an extended return. At 47.845 s, R3 already had
+90.12 mm of liftoff margin. The 47.480 s cut still gave R3
+89.61 mm. A longer second WAVE bout selected L1 with +89.15 mm
and no hold. Other cutpoints lost receiver selection or swing
clearance. Increasing the second-return speed to 0.08 m/s
still authorized R3 and later stopped on the native estimator's
velocity domain.

Two static simulated shims were placed where R2 was due to
land, with 6 and 14 mm tops. The unchanged trace predicted first
interaction at 47.420 and 47.380 s respectively. Both disturbed
the route before receiver selection. The 6 mm run stopped near
0.252 m/s. The 14 mm run completed with missing WALK trace
samples and no second exchange. Neither is an eligible coverage
case. The flat-ground route and both extended-return gates
remain the qualification inputs. The measured-support CTest
continues to exercise two successful held and extended returns.

The observer, independent verifier and regression assertions are
retained. The load-transfer and corroborated anchor-selection
experiments used for the comparative replays remain archived,
with no gait authority change from this batch. The retained
server passed the four focused CTests. The existing early-handoff
assertion fails on the archived experimental build because it
expects early yield without explicitly enabling the archived
build's yield option. It passes on the retained build. Replays
and scene files are in
`/var/tmp/hexapod-deferred-wave-A8x5M2`.

### Capture the receiver conflict and compare the two handoff changes

The return audit now reports each receiver's initial liftoff clearance,
the wait before authorization, changes in fused contact at authorization,
the measured feet and normal loads at selection, and both nominal
departure estimates and actual support-hold markers. Run
`python3 scripts/analyze_wave_reach.py --tripod-returns CASE_DIR`
from the repository root on a retained lockstep trace.

The reference L2 selection at 39.365 s had −9.47 mm of clearance
and waited 65 ms. R3 was carrying 3.27 N when L2 was selected.
The planner held R3 at 39.390 s, 25 ms into that wait. The fitted
return needed 519 ms versus 346 ms remaining on the nominal schedule,
then passed independent clearance, touchdown and following-release
checks. At the ordinary late-height return R3 could lift immediately.
The next planned support departure was estimated at 603 ms.

#### Separate load transfer from anchor selection

The archived late-height comparison used the same binary and changed
the receiver feedback with donor relief, and the issued-anchor
observer, independently.

| Load transfer | Anchor observation | Clearance | Second reception |
| --- | --- | --- | --- |
| Off | Off | 260/261 | No selection |
| Off | On | 260/261 | No selection |
| On | Off | 261/261 | No selection |
| On | On | 261/261 | L3 to R3, immediate authorization |

The physics checksum matched within each pair of rows with the same
load-transfer setting. Load transfer alone closed R2's support exchange
and clearance miss. Anchor observation described the late L3 handoff
when it was present. It added no extended return on that route.

On the early-height route the combined options kept 261/261 clearance
and reduced the second WAVE progress ratio from 75.50% to 75.21%.
The nominal-height run had the same physics with both options on and
off, and still did not exercise an owned WAVE step. On the yaw route
the combined options closed the missing owned-step and support-exchange
coverage. It cleared 264/264 swings, versus 267/267 without the options.
Second WAVE progress moved from 78.19% to 76.97% and continued to clear
the 70% gate. All four routes still lack the second extended return.

#### Target the second support conflict

Two repeat-reference routes reused the first WAVE-to-TRIPOD command
sequence, one after standing and one after another RIPPLE bout. Both
reached the native estimator's velocity boundary before a second
receiver could be scored. Cuts at 47.295 and 47.345 s, while R2 owned
the outgoing WAVE step, selected L2 with R3 roughly 22 and 33 ms from
its nominal departure respectively. With the original return heading,
L2 was authorized immediately on both. A forward-heading return at
47.295 s produced −10.20 mm of initial clearance and a 15 ms observed
wait. L3 regained fused contact on the authorization tick. The
right-heading return produced −10.55 mm and a 5 ms wait. Neither hold
lasted long enough to trigger a borrowed support swing.

The forward route also verified an inherited deferral. L3 was deferred
at 47.380 s, after the request for TRIPOD and during R2's owned WAVE
step. Its ordinary swing began at 47.460 s and landed under load at
47.840 s. The observer now follows those inherited deferrals in TRIPOD.
It uses the existing pending leg and retains the independent raw proof
in the qualifier. Clearance was 255/255 and the physics checksum
matched the earlier forward route. The genuine receiver conflict
and the extended-swing gate are distinct checks on this route.

#### Preserve the support check for a still-planted deferral

At the 47.315 and 47.325 s forward cuts, L3 received its first
swing command at 47.460 s despite a negative support margin
of about −9 mm and 4.55 and 3.62 N of measured load respectively.
Both feet subsequently flew. This was a release authorization
failure. The general liftoff hold had ended at the nominal phase
boundary even though the inherited deferral still existed.

The coordinated simulation path now applies the existing support
decision to deferred TRIPOD feet while their preceding command
used stance. Once a foot has entered swing, this check cannot
reapply stance. The two cuts delayed L3's first command to
47.465 and 47.480 s respectively, both with about +90 mm of
support clearance. Independent flight and touchdown proof
passed in both runs. Clearance remained 258/258 and 255/255.
Post-return progress was 91.2% and 93.5% and both runs had
zero held solver samples. The original forward comparison
and the 261/261 late-height comparison kept identical physics
with the check in place.

The second extended return is still open. The 47.315 s case
left L2 blocked for 5 ms after the guard, and the 47.325 s
case released it immediately. Neither produced a support
hold for R3. Keep the live extended-return gate separate from
the now-verified release authorization and deferred lifecycle.
The next coverage case should reproduce a missing L3 support
that persists through the scheduled departure of R3. Moving
the cut by one or two bus ticks has changed when L3 touched,
but has yet to preserve that overlap.

The measured reception audit, inherited deferral observation
and narrow support check are retained. The load-transfer and
anchor-selection alternatives remain archived on the
experimental plant. Batch settings, scripts and line-by-line
evidence are in /var/tmp/hexapod-return-coverage-X0F3sz.

### Preserve a support hold when its scheduled edge precedes receiver dwell

The reception audit now distinguishes a scheduled support departure
from the emitted kinematics and liftoff authorization on that sample.
It also records the receiver's first independently confirmed clearance.
In the known extended return, R3 became due 25 ms after L2 was selected
and L2 remained blocked for 65 ms. In the ordinary forward return,
R3 became due at the same 15 ms tick that L2 gained authorization.

The qualifier now supports an unpaced simulation screen. The logical
5 ms step, physics, estimator handoff and qualification thresholds all
remain in use. Two archived controls matched their paced physics and
event records exactly in about 32 s per run. The retained nominal
case passed 273/273 swings with matching physics and command progress
in both pacing modes.

The 0.155 m forward return at 47.345 s blocked L2 for 25 ms.
R3 became due after 20 ms. The ordinary stability check kept it planted,
and both feet were authorized 5 ms later. A near variant with a
0.12 rad heading kept L2 blocked for 50 ms. R3 again became due after
20 ms and remained in stance under the stability check until both
were authorized. The exchange could never borrow R3 after completing
its receiver dwell because the one planned stance-to-swing edge had
already passed. The paced repeat reproduced the complete physics
trace and the missed exchange.

The pilot adopted a support that the stability check was already
keeping planted. It checked current contact against the previous
ground reference and kept the existing dwell. Adoption required
fresh decisions that the receiver was still waiting and that the
support foot was still held. The focused pilot test passed both
the continued hold and a receiver that was authorized as the
dwell finished. The 25 ms wait and late-height live controls
had identical physics with the adoption trial enabled.

The 50 ms case adopted R3 at 47.750 s. Its swing budget was
already infeasible when it accepted the hold. The preview needed
710 ms at acquisition, before adding the 40 ms servo response
allowance, against a 695 ms maximum swing. The successful first
return needed 329 ms before that allowance, within 644 ms at
acquisition. The same early preview distinguishes both cases.
At the release check
the controller needed 817 ms in a 414 ms window and correctly
refused the slot. The preceding trace put the waypoint travel
alone at 633 ms, so retiming those same waypoints cannot make
the 414 ms window fit. The change also split R3's nominal
departure into a counted 5 ms interval with stance commands
throughout and no later confirmed extended return. The pilot
cleared 257/258 scored swings and still failed the second return.

The support adoption pilot and its fixture are archived. The
retained changes are unpaced screening and the reception audit,
including rejected travel budgets. The next controller change
needs to check the travel budget before accepting a support hold
and produce a feasible return from the issued foothold. The 50 ms
trace and the 25 ms recovery control are the paired regressions
for that work. Neither the safety gates nor the extended-return
coverage gate has changed. Settings and evidence are in
/var/tmp/hexapod-receiver-overlap-aoC4c0.

### Fit and execute a compact return from the issued foothold

The large return budget came from planning a nominal apex and landing
after the support foot had waited through the receiver's swing. At
acquisition in the 50 ms conflict, R3's issued toe was about 17 mm
below the measured support reference. A straight lift still required
too much tibia travel. With the recorded issued angles and the WSL
4 rad/s limits, an 8 mm straight lift required about 417 ms. An
18 mm outward offset reduced that lower bound to 304 ms. The outward
component kept the knee from having to flex as far to lift the toe.

The exchange now checks a compact fit before adopting a still-planted
support held by stability. It preserves the scheduled swing interval
while keeping stance commands in force. At release it fits again
from the actual issued joints and uses the existing bounded time
window. The actuator-rate fit includes an outward lift, time at the
apex and a return to the issued foothold on the measured plane.
The controller executes that fitted path. The stance command stays
in force on the booking tick so the nominal swing cannot jump in
ahead of the fitted command. Existing flight and touchdown checks
still decide whether the return completed.

A first clearance-only fit booked 281 ms and reached only 0.65 mm
of measured clearance. Allowing the loaded foot to track the apex
inside the existing slot closed the 50 ms case. R3 was held at
47.750 s, booked at 48.000 s and first commanded at 48.005 s.
The available extension gave a 426.417 ms fit against 189.066 ms
remaining on the ordinary schedule. Measured middle clearance
reached 19.64 mm. R3 completed touchdown at 48.440 s, and the next
release was authorized with three loaded supports. The case cleared
258/258 swings, verified both extended returns and collected
97.1% of commanded translation on the final TRIPOD bout. Peak
penetration was 1.62 mm and there were zero held solver samples.

Paced and unpaced runs of the targeted case matched their complete
physics checksum and scores. The 25 ms recovery and 261/261
late-height controls kept identical physics. The returned controller
code and focused tests are retained. The integrated passing replay
uses the archived WAVE preparation settings and source. Repeating
the same commands on the retained tree times out in an earlier L3
WAVE landing at 46.030 s, before the second return. That replay
still requires upstream WAVE qualification. Copies of the binaries,
settings and trace evidence are under
/var/tmp/hexapod-compact-return-anvHdA.

### Keep the fitted WAVE command through loaded touchdown

The retained 50 ms case previously timed out while landing L3 at
46.030 s. Its planned target had already passed below the last ground
reference. Pairing each fitted Cartesian target with the subsequent
issued joint positions showed that the issued toe deviated 53.3 mm
from the target at 80 ms. The ordinary lift assist could still
modify this fitted swing because it only deferred to the executor
when ground following was active. The fitted leg now keeps control
of its trajectory through touchdown. The actuator and safety clamps
still run. The replay audit reports the fitted-to-issued separation
and the physical load at outcome.

Exclusive ownership alone reduced the fitted-to-issued error to
trace precision, but physical clearance failed. The original 135 ms
fit did not raise the issued waypoint enough from its starting pose.
A rising waypoint alone also failed to lift the loaded foot. A trial
of donor relief reproduced the same L3 miss. The free-joint predictor
remains a waypoint screen, and observed clearance and load determine
whether the foot has flown and landed.

The coordinated WAVE ascent option now checks for positive toe rise
from the issued pose. Where the ordinary candidates cannot provide
that rise, it can use a short outward arc back to the projected
foothold. The fit assigns any spare ascent time to holding the apex.
The ground-referenced landing uses one actuator time constant plus
two contact samples inside the original support forecast and hard
deadline. The executor requires two fresh loaded contact samples
after arrival before it can return the slot. A 40 ms actuator-only
reserve produced 7.34 mm of physical clearance but timed out without
loaded contact. A 50 ms reserve gave the earlier descent time needed
for both load samples.

On the retained build, L3 started at 45.810 s with a 165 ms fitted
slot and 24 ms of apex budget. It reached 6.42 mm peak clearance.
The trace showed consecutive loaded samples by 46.020 s, and the
executor completed at 46.025 s with 1.85 N of load, within the
215 ms total budget. The paired 25 ms route landed the same WAVE
step. The paced and unpaced 50 ms runs matched their full physics
digest and scores. The nominal control passed 273/273 swings and
reproduced its previous digest. Seven focused CTests passed.

With only the touchdown change, the two routes each scored
257/258. In both, the remaining clearance miss
is L3's first short TRIPOD swing at 47.450 s, after the 120 to
155 mm height request change. The 50 ms trace shows a 60 mm
Cartesian step from the last issued stance target and an issued toe
27 mm below the measured support reference at first command.
Seeding that swing from its issued angles alone was insufficient.
The diagnostic that held the new request at 140 mm until 47.800 s
cleared all 258 swings, including 14.5 mm on L3, and missed command
progress on that short plateau. The scored 155 mm command sequence
and its gates stay in use. Comparative replay logs, settings, and
audits are under /var/tmp/hexapod-wave-touchdown-QmWyim.

### Shape the body-height rise at TRIPOD entry

A recent loaded WAVE landing establishes the posture for the rising
TRIPOD request. On the simulation support-exchange path, the return
now starts from the measured height and raises the reference at the
configured body-height slew rate. The original request remains the
destination. Lower requests and the governor's protective squat
still take effect immediately. Starting the rise above the support
plane had spent the first short swing undoing stance preload.

Both retained-tree repeats cleared 258/258. L3 reached 17.18 mm of
middle clearance on the original 155 mm route and 17.95 mm on the
short-wait control. Final TRIPOD command progress was 98.8% and
98.0%, respectively. Peak penetration was 1.62 mm and every solver
sample was usable. The nominal route kept its 273/273 score and
physics digest. Paced and unpaced runs matched on the 155 mm route.

The original double-return coverage gate remains separate. In the
retained replay, support was already judged safe when L2 and R3
became due. The older archived plant had reached those phase edges
earlier while the receiver was still blocked. Four nearby return
times from 47.315 to 47.370 s also cleared all swings but did not
exercise another extended return. The archived contention replay and
the focused continued-hold test remain the evidence for that path.

The retained WAVE touchdown and height-rise route is runnable from
the repository root with the existing simulation-only options. The
new named case requires a recorded loaded WAVE landing and scores it
against independent physics samples and the booked deadline. The
double-exchange cases retain their two-return requirement.

```bash
scripts/qualify_gait_handoffs.py --case wave-tripod-height-rise --unpaced \
  --wave-support-exchange --wave-exchange-reach-shift --wave-ascent-wait \
  --release-clock --shared-landing --tripod-bounded-return --tripod-return-traction \
  --tripod-issued-start --tripod-issued-start-at-ms 40735 --tripod-lift-first \
  --tripod-entry-phase-hold --tripod-travel-audit --wave-slot-audit \
  --wave-motion-shadow --keep-traces --output /tmp/wave-tripod-height-rise
```

### Receiver contention and standing height comparison

The focused TRIPOD test uses the production support checker during
the second return. It reproduces the archived ordering with L2 due
first and R3 due 20 ms later. The short control restores support at
25 ms and leaves the hold with the stability checker. The 50 ms
branch adopts the existing R3 stance hold, fits the return from the
issued angles and confirms that the next departure is authorized.
The compact path now requires two consecutive, fresh contact
observations above the existing 1 N load threshold after flight.
The test checks that two touching samples without load and a repeated
loaded sample cannot finish the return.

The first raised-support replay found that R2 could carry more than
2 N on a 3 mm block while the simulator reported its contact false.
The raw contact report considered the plane and terrain attachment
only. The simulator now includes static supporting surfaces whose
normal faces up into the foot. Side and underside contacts and
independently dynamic bodies do not qualify. The retained scene
lands R2 on the block during the second handoff. The qualification
checks independently for a plane gap above 2 mm, force above 1 N
and consecutive reported contacts. The previous simulator recorded
16 loaded samples in the window and zero reported contacts. The
corrected simulator reported 16 loaded contact samples and passed
258/258 swings.

The raised-support replay and a 6 mm companion did not recreate the
second compact return. With the corrected contact report, both
selected L2 once support was available and finished all 258 swings.
A separate perturbation under R1 affected the earlier WAVE landing
and did not provide a valid conflict sample. The double-return
requirement remains in place. The retained controller has the
focused conflict test and the full two-return physical evidence
still comes from the archived WAVE preparation route.

For the height comparison, the second WAVE bout requests 120 mm.
The TRIPOD return uses the same timing and planar command in all
three cases.

| TRIPOD height request | Clear swings | Remaining clearance miss |
| --- | --- | --- |
| 155 mm | 258/258 | None |
| 120 mm | 257/258 | R1 remains in contact through the swing |
| 110 mm | 253/255 | R1 remains in contact and R3 reaches 0.89 mm |

R1's first issued-to-planned foot displacement was 88–94 mm in the
level and falling cases, and the foot was still carrying about
3–3.5 N on entry to swing despite a positive geometric support
margin. The issued position moved while the physical foot remained
loaded. A symmetric height ramp retained these misses. A longer
generic lift-assist interval regressed the earlier handoff. A
low-height-only diagnostic cleared the level case, with 255/255
swings, but R1 still failed in the falling case. These trials were
removed. The remaining work is to transfer measured load before
accepting the short departure and then fit its initial lift from
the issued position.

The command above accepts the additional named cases through
`--case wave-tripod-height-level`, `--case wave-tripod-height-fall`
and `--case wave-tripod-raised-support`. The raised-support case
writes its small scene into the output directory. Logs and tested
binaries are under `/var/tmp/hexapod-contention-UZsFOe`.

### Measured load transfer on the level and falling returns

R1 starts its first scheduled swing with 3.03 N at 120 mm and
3.52 N at 110 mm. Its previously issued foot command is still
6–8 mm below the measured contact height. The largest synchronized
planned-to-issued foot error during the swing is 88 mm and 95 mm,
respectively. The same three other stance feet carry load across
two samples by 5 ms in both cases, but R1 never stays at or below
1 N for two consecutive samples during either swing.

The 110 mm route shows why counting loaded feet at liftoff is
insufficient. R3, L2 and L1 carry load when R1 is due. The phase
forecast gives L2 only 23 ms and R3 only 48 ms of remaining stance.
Measured geometry and actuator travel admit an 18 mm lift fitted
from R1's issued joints in 230 ms on the level route and 255 ms on
the falling route. Allowing 80 ms for the actuators to respond
increases those budgets to 310 ms and 335 ms. The forecast assumes
fixed anchors, so it establishes geometric opportunity only. The
rising control confirms the actual sequence. R1 unloads by 215 ms,
has simultaneous loaded support by 225 ms, and clears 2 mm without
contact by 265 ms.

L3 lands before R1 on the falling replay. Its load falls from
4.41 N at touchdown to 0.79 N ten milliseconds later. Preserving
its last issued contact depth through early stance raised the
subsequent load to 1.1–1.5 N for much of the first 80 ms, but
R1 still carried over 5 N and stayed on the ground. The screen
cleared 254/255 swings on both low routes and 258/258 on the rising
control. A separate 80 ms donor hold with proportional preload
cleared 255/255 on the level route only after its timeout released
the ordinary swing. Neither low route met the measured release
condition during the hold. Receiver depth integration had the same
clearance scores. A direct fitted swing started on the level route
but failed its lift deadline. The more aggressive fit kept R1 in
contact. The falling route did not qualify a ready support group
at the scheduled edge. The controller trials were removed.

The next controller step belongs in the support exchange. Commit
a specific transfer group whose feet can remain planted for the
fitted swing plus landing response. If a required receiver has not
settled, preserve any short-lived supporting contacts and use the
body-motion budget to hold the group's reach. Reassess with two
fresh samples showing the same receiving feet loaded and the donor
unloaded, then fit from the live issued joints. If the reservation
expires, cancel and replan the departure. The timed hold's timeout
cannot serve as release evidence. Verify level, falling, rising,
raised support and the archived two-return conflict against the
same clearance and progress gates.

The \`--tripod-returns\` audit in \`scripts/analyze_wave_reach.py\`
now reports the load at each first swing command, remaining stance
time for its supporting feet, confirmed donor unload and clearance,
and synchronized plan-to-issued error. Raw traces, fit inputs and
experiment binaries are under \`/var/tmp/hexapod-return-load-dGqrXt\`.

After restoring the controller, all seven focused control and gait
CTests passed. The three named unpaced replays matched their prior
physics digests and reproduced the clearance scores in the table.
The rising replay passed. The level and falling replays still failed
swing clearance.

### Reserve a measured TRIPOD step and hand back from the issued pose

The simulation screen reserves a receiving triangle when a loaded
departure overlaps two imminent supporting-foot departures. It locks
the contact anchors, carries over the issued normal preload and slows
body demand while the groups exchange load. The same three receiving
feet must carry load and the donor must be at or below 1 N for two
consecutive new samples. The fit starts from the last issued joints
and fits within the reach of the braked body path. If no fit is
available before the preparation deadline, the scheduled departure
is cancelled and the ordinary swing is suppressed for that cycle.

A reservation that merely held the original anchors reduced R1's load
but also lost up to 8 mm of body height as it erased the receiving
feet's preload. It timed out on both low routes. Preserving the
preload let the incoming group carry R1's weight. The fitted step
keeps time for landing and searches for load through light contact
within the existing correction bound. A finished step needs two fresh,
loaded landing samples. The qualifier checks the load transfer,
clearance, and landing independently against the physics trace.
A cancelled step fails the measured return check.

R1 cleared 15.32 mm at 120 mm and 7.76 mm at 110 mm. Returning
directly to the ordinary stance command after the step was the next
failure. On the falling route, the largest synchronized planned-to-issued
error at handback was 80.57 mm. The body accelerated past the fusion
velocity limit despite successful flight and loaded touchdown. The
controller now seeds the handback from the issued joints and gradually
returns stance control and body demand over two actuator time constants.
The same error was 3.64 mm on the falling replay after this correction.

With one reserved step, the level replay passed 255/255. The falling
replay finished 254/255 and collected 82.1% of the final TRIPOD
command. R3 remained loaded at the following synchronized departure.
The rising and raised-support controls passed 258/258 and kept their
previous physics digests. The screen is opt-in through
\`--tripod-measured-return\`, added to the qualification command above.
The experiment and its same-binary reference are under
\`/var/tmp/hexapod-return-reservation-t6wZFE\`.

A follow-up reservation also lifted R3 on the falling route. Using
only the compact step's required actuator time plus an 80 ms apex
reserve verified two releases and landings, with 12.95 mm of R3
clearance and 72.7% command progress. The next ordinary R3 stride
still dragged. Trying the ordinary landing point for the fitted
follow-up also left a repeated R3 miss and dropped progress to 69.6%.
The extra reservations changed the time of the miss and reduced
stride count. The one-step screen is retained and the follow-up
variants are archived.

At the retained falling route's 49.180 s departure, R3, L2 and R1
begin their ordinary swing together with 3.6 N, 2.6 N and 1.6 N
respectively. L3, R2 and L1 have just planted and each carries
more than 1 N at that edge. L1 falls below 1 N about 25 ms later.
The support change belongs to the whole tripod. The next test
should establish a receiving window that covers all three issued
swing paths and the following stance, then fit or defer the group
as a unit. Another isolated compact return adds delay while leaving
the simultaneous departure path unchanged.

The nominal control passed all 273 swings with its recorded physics
digest. The archived conflict route still cleared 258/258 on the
current tree with one extended return. It reproduced the same physics
with the screen enabled and disabled. The two-return qualification
remains open on the current tree.

All seven focused CTests passed on the rebuilt server. Paced and
unpaced level and falling repeats matched their physics digests,
step evidence and clearance scores. With the screen disabled on the
same binary, both low-height routes reproduced their original physics
digests and scores.

### Synchronized TRIPOD release after the measured return

The falling-height replay identified the next simultaneous departure
of R3, L2 and R1 as a separate contact transfer. On the preceding
build, the receiving tripod carried 46.2% of the measured load at
that edge and as little as 20.0% during the ensuing swing. It lost
confirmed support on one or more feet within 25 ms. All three
outgoing feet never achieved confirmed flight together. The
synchronized-departure audit now summarizes both tripods' loads
and the first two-sample clearance and transfer observations across
the post-handoff TRIPOD bout.

The opt-in trial prepares the next synchronized outgoing group that
includes the foot that completed the measured return. The opposite
tripod has a fixed anchor set. The outgoing feet stay commanded in
stance during preparation. All three outgoing loads must be at or
below 1 N while the three receiving feet are loaded, for two new
samples. All three joint trajectories must fit the same support
window before any is issued. A missing fit or expired preparation
cancels the reservation. The release proof uses simultaneous launch
and independent physics checks for every member.

Early trials reached the transfer too late or consumed too much of
the stride. Bounded reduction of commanded preload brought the
transfer forward. Referencing the lift to the measured ground
through ascent and descent recovered clearance on R3 as the chassis
settled. The controller now uses the simulator's same-sample contact
bits for group touchdown confirmation. A transient raw contact loss
had been hidden by the fused stance state in the previous trial.
The 380 ms joint slot leaves the existing bounded landing search
available after the fitted trajectory.

The falling replay reserved the group at 49.180 s, released all
three feet at 49.285 s, and completed the last loaded touchdown
at 49.660 s. Peak clearance was 8.06 mm for R3, 5.87 mm for L2
and 13.65 mm for R1. Every scored swing cleared, including the
original R1 return. During the common swing interval the receiving
tripod carried at least 85.6% of the measured normal load. Individual
receiving contacts briefly lost measured load on 16 samples, so the
geometric support forecast still needs qualification under more
varied terrain and motion.

| Replay | Cleared swings | Final TRIPOD command progress |
| --- | ---: | ---: |
| Level, 120 mm | 255/255 | 81.94% |
| Falling, 110 mm | 252/252 | 70.01% |
| Rising, 155 mm | 258/258 | 98.83% |
| Raised support | 258/258 | 98.93% |

From the repository root, add `--tripod-measured-return --tripod-group-return` to the height replay
command above and select `--case wave-tripod-height-fall`. The qualifier requires a
verified group in the falling case and counts each outgoing foot's
flight and loaded touchdown. The low-height progress margin is
0.012 percentage points against the 70% gate. The measured group
remains a simulation opt-in. The next qualification work is to
increase progress margin and cover neighboring handoff timing and
support deformation while preserving the measured group checks.

All seven focused CTests passed, including a check that two ready
members cannot launch while a third still carries load. The paced
and unpaced copies of the named level and falling routes matched
their physics digests. The rising and raised-support controls also
kept their prior digests.

Moving the falling transition 5 ms earlier still verified the
group, cleared 252/252 and collected 71.35%. Moving it 5 ms later
exposed a separate missed reservation on the first R1 swing.
R3 was still due 85 ms after R1, beyond the 80 ms preload window.
The group screen now checks competing departures through the
existing actuator budget, which includes travel as well as preload
response. With that check, the late variant verified the first R1
return, cleared 255/255 and collected 81.53%. Its ordinary
synchronized release stayed on the ordinary path. The named
group-proof requirement was therefore unexercised on that variant.

Using the raw contact bits alone to acquire the group also exercised
the late variant's group, and all three flights and loaded landings
were verified. The late variant then collected 69.76%, and the
passing level control acquired an additional group whose L2
touchdown did not qualify. That acquisition change was removed.
The retained controller uses the measured support gate at acquisition
and matched raw simulation samples during the group step. The
qualification logs and candidate binaries are under
`/var/tmp/hexapod-tripod-group-g0NA7H`.

### Preserve tracking through group touchdown and qualify uneven support

The group swing itself averaged about 53 mm/s along the commanded
50 mm/s route. The larger shortfall came after touchdown. The body
averaged under 1 mm/s during the first 80 ms of stance handback and
about 13 mm/s over the next 420 ms. Moving the entire outgoing
group's landing positions forward by 19 mm kept the measured flight
and landing proofs but reduced final progress to 69.59%. Applying
the already measured forward velocity as a handback command also
kept the flight proofs and scored 69.73%.

The measured group temporarily reduces the body demand while its
support anchors own the stance targets. Feeding that temporary
demand into the integral update treated the hold as a route change
and accumulated braking feedback while the feet were anchored.
With group return selected, the tracker carries its integral in
the current body axes through group ownership and the full stance
handback. The integral
does not contribute to the command inside that window. Ordinary
tracking resumes from the retained state and still obeys its
acceleration limits. The temporary hold continues to determine the
emitted stance targets. A focused regression exercises both the
preserved memory and the inhibited output.

Pausing accumulation during the reserved swing alone raised progress
to 78.24% but left L3 dragging at the next ordinary release. Carrying
the pause through touchdown handback cleared all 252 flat falling
swings and raised progress to 86.42%. The level control kept
255/255 and 81.94%. The alternatives with a second compact exchange
and a separate cadence demand did not pass. The former cleared L3
but introduced a measured miss for L1, a landing timeout for R2,
and two clearance misses on the cycle after that.

Two new falling-height qualification cases exercise uneven support
while the measured group is actually swinging:

- `wave-tripod-fall-raised-r2` places a 3 mm platform under R2.
- `wave-tripod-fall-raised-l1` places a 2 mm platform under L1.

Use either with the same measured-return and group-return flags as
the flat falling case. The runner confirms consecutive loaded
samples above the plane on the platform during the common measured
group interval. It also requires the normal flight, landing,
clearance and progress gates. A platform that coincides with
neither the reserved support nor the active swing cannot satisfy
the raised-support witness.

The 3 mm R2 case verified the group on the preceding controller
but scored 69.09% progress with an L3 miss in the following swing.
The 2 mm L1 case cleared all 252 swings at 70.56%. Tracking memory
alone took both above 84% while L3 still dragged on its next
ordinary swing. The timing 5 ms early also exposed this miss.

### Resume ordinary TRIPOD from measured group touchdown

The group has an independent clock. Once all three feet have
recorded a valid landing and completed the stance handback, the
ordinary clock can still be partway through a virtual swing
for those same feet. That virtual phase shortened the next
group's available lift window. At handback the steady
TRIPOD schedule now adopts the measured group's stance start
if all three feet are still in matching measured contact and
carry load. The update requires a current scheduler sample
outside a gait transition, and only advances a group that the
scheduler still considers in swing. The following tick uses
the usual release and support checks. Failed or interrupted
group returns cannot hand a touchdown to the scheduler.

| Group-return screen | Cleared | Final TRIPOD command progress |
| --- | ---: | ---: |
| Falling height, flat | 255/255 | 84.33% |
| Falling height, 5 ms early | 255/255 | 84.12% |
| Falling height, 3 mm under R2 | 255/255 | 83.94% |
| Falling height, 2 mm under L1 | 255/255 | 84.14% |
| Level height control | 255/255 | 81.94% |

The raised R2 and L1 routes recorded 73 and 69 loaded platform
samples during the verified group interval. The flat route
5 ms late cleared 255/255 at 81.53% on its ordinary return.
It verified the initial fitted foot and did not book a group,
so it still does not qualify as group coverage. The early
comparison is available as `--case wave-tripod-fall-5-early`.
The rising and original raised-support controls also pass
258/258. Paced runs of the flat and R2-platform replays match
their unpaced physics digests, progress, and measured return
evidence. The eight focused gait and control tests pass, including
a check that the scheduler resumes the completed tripod in stance
and rejects stale schedule data. No run in this batch held a state.
All group experiments require the existing simulation opt-in.
Logs and tested builds are under `/var/tmp/hexapod-tripod-progress-amyq8P`.

### Stop and reverse during the fitted return

Two stop-and-restart replays interrupted the flat falling route.
The first stopped at 49.430 s during the fitted flight and the
second at 49.700 s during stance handback. Each waited 1.030 s
before restarting. All six feet carried more than 1 N together
within 255 ms and 10 ms respectively. The restart collected
90.31% and 87.18% of the new command. The stop discarded the in-flight reservation before scheduler
touchdown. Both stop replays recorded zero held states and cleared
every completed swing.

A command reversal at 49.700 s completed the measured handback
and collected 94.49% in the reverse direction. All 255 swings
cleared. The existing aggregate scorer still marks the truncated
pre-change segments below 70% and the deliberate in-flight
interruption as an unfinished return. These were interruption
diagnostics under the existing gates.

### Require raw contact at the initial loaded touchdown

A neighboring 112 mm body-height request exposed a difference
between the fused foot state and contact measured by the physics
engine. R1 cleared 7.15 mm. Two loaded raw samples in sequence
were followed by one with 1.22 N of step impulse but no current
contact. The fused state still reported support, so the controller
ended the step on that third sample and the independent landing
proof failed.

Using raw contact by itself moved the nominal flat landing one
tick earlier and brought back the next L3 clearance miss. The
initial measured return now keeps its fused stance and load
checks and requires matching raw contact for both loaded samples
when group return is selected. This keeps the proven nominal
touchdown and allows the 112 mm foot to finish its bounded
landing search. A control test keeps the fused state and normal
load high while removing the simulated contact bit, then
requires two confirming raw samples.

| Neighboring falling route | Cleared | Final TRIPOD command progress | Measured return |
| --- | ---: | ---: | --- |
| 108 mm, 50 mm/s | 255/255 | 87.74% | Initial foot and group verified |
| 112 mm, 50 mm/s | 255/255 | 81.09% | Initial foot and group verified |
| 110 mm, 55 mm/s | 255/255 | 81.65% | Initial foot and group verified |
| 110 mm, 45 mm/s | 255/255 | 78.71% | Initial foot verified, ordinary group release |

The slower route clears the ordinary swing and remains a coverage
comparison for group booking. The named 112 mm regression is
available through `--case wave-tripod-fall-112mm` with the
group-return flags. The 70% progress and measured-contact gates
are used for that route.

The paced 112 mm replay reproduced the unpaced physics digest,
command progress, and landing evidence. The seven earlier named
cases still pass with the raw-contact check. The nominal replay
with group return off clears 273/273 and matches the prior
physics digest. All eight focused CTests pass.

### Repeated handoffs under changing commands

The next software batch checks whether several WAVE-to-TRIPOD
transfers can complete as the command changes.

1. Qualify a deliberate stop in fitted flight, a stop during
   handback, and a reversal during handback. Require a trace
   witness for interrupting the owned motion, physical support
   before restart, and progress on the resumed command. Keep the
   usual physics and clearance gates and the 70% progress gate
   on uninterrupted commands.
2. Reproduce the archived two-return contention case on the
   current tree. Check which receiving contact or stance window
   makes each release ordinary, fitted, or deferred. Add a
   repeated diagonal route with a yaw change. Require the
   archived contention case to prove two fitted returns and
   evaluate ordinary releases by their physical outcome on the
   mixed-motion route.
3. Specify the observations needed for real hardware admission.
   The simulated release path uses fresh contact and normal
   load per foot. The physical contact switches and aggregate
   current need a different evidence rule. Define the behavior
   when a switch is stale or unavailable before considering any
   hardware authority.

The group controller stays a simulation opt-in for this batch.

#### Interruption and repeated return results

The three named interruption cases pass. Cancelling the active group
at 49.430 s records all three cancellations, including two feet with
confirmed flight. Six feet recover two consecutive loaded samples in
310 ms and the restart collects 90.31% of the resumed command.
Stopping during handback records the cancellation, recovers six
loaded feet in 15 ms on the retained controller, and collects 87.06%
after restart.
The original reversal reached the measured stance start after the
command changed and collected 94.49%. The ground-referenced handback
below briefly loses R1 contact at expiry, so the ordinary scheduler
keeps its phase. The next departure checks the available support and
reverse progress is 94.15%. The reversal test accepts a confirmed
phase adoption or an ordinary authorized departure with measured
support after handback.

The archived contention scenario clears 258/258 on the current
controller and confirms the first fitted return. In the archive with
two fitted returns, L3 was clear at the second L2 selection, so L2
waited 50 ms for support and the stability checker held R3.
On the current tree L3, R2, and L1 already carry load, L2 releases
immediately, and R3 is authorized 15 ms later. The strict
two-return coverage gate still reports one fitted return. This
is recorded as missing coverage of the second contention path.
The focused contention test and the archived physical replay
cover that path independently.

Use the falling-height group-return command with
`--case wave-tripod-stop-in-flight`, `--case wave-tripod-stop-in-handback`,
or `--case wave-tripod-reverse-in-handback`. The scorer requires the
specific interruption evidence and uses the usual gates for completed
swings, physics, and the resumed command. The mixed-motion case is
`--case wave-tripod-repeated-diagonal`. Its controller trace and the
existing `scripts/analyze_wave_reach.py --tripod-returns` report the
receiving contacts, support holds, and fitted returns.

The archived binary still reproduces both returns and the original
physics digest. The strict comparison can be run with the same height-rise
options and `--case double-exchange-height-rise-contention`. It keeps
the two-return gate independently of the normal height-rise regression.

#### Keep landing depth at the outer reach boundary

The diagonal replay first stopped at 50.625 s. L2 flew and made light
contact, but never confirmed two loaded samples in its landing window.
At the deadline the landing search had used its full 14 mm allowance.
The workspace projection held XY and left the command about 8 mm
above the recorded ground. The controller now uses the existing
fixed-height workspace projection when a group foot actively seeks
load, lowering at a bounded horizontal cost within the same reach
and landing budgets. L2 moves inward by at most about 11 mm on this
route and completes the measured landing.

With landing corrected, the ordinary stance blend could still
command R3 about 23 mm below its contact plane and L3 above its contact
plane while the robot was transferring load. Ground-relative bounds
on the handback prevent additional artificial preload and lift from
the normal stance command. Existing issued targets deeper than the
bound can return gradually. The full diagonal route now completes
with usable fusion throughout. It collects 72.08% and 102.89% on the
two diagonal TRIPOD bouts and 78.17% on the intervening WAVE bout.
The flat falling, earlier transition, 112 mm, and both raised group
controls clear every swing.

The diagonal route still scores 290/294 swings. The remaining misses
are an ordinary R3 TRIPOD departure with 5.52 N still on the donor,
two WAVE R1 departures, and one held L1 WAVE slot. In the first R1
miss the stability hold expires with 2.20 N on the donor and lift
permission still false. A short fitted L3 step later misses its lift
deadline as well. Sending every negative WAVE support decision to the deferred-step
owner regressed the earlier WAVE bout. Repeating the trial only when
a support hold expired still regressed that bout. Both pilots were
removed. The next controller step needs explicit ownership of an
unauthorized departure through expiry, with a distinct outcome for
replanning and a fresh authorization before issuing swing.

Paced repetitions reproduce the diagonal and in-flight-stop physics
digests and scores. The named standard group replays and eight
focused CTests pass. Logs and comparison binaries are in
`/var/tmp/hexapod-repeated-handoffs-RMkyaM`.

#### Hardware evidence for a future handoff pilot

A foot switch can report closure at its trip point. Aggregate servo
current can report an abnormal supply load. Neither observation
identifies the normal force at an individual foot. The firmware's
command echo can seed a reachable target and cannot establish physical
clearance or a measured ground anchor. The simulator's loaded group
release remains behind its simulation evidence check.

A future hardware observer needs the following before it can report
a usable support observation.

- Record per-foot configured and healthy state, the debounced switch
  state, and the acquisition sequence and time of the switch scan.
  A connected, healthy open switch is distinct from a missing or
  unqualified switch. Confirm each channel's response during bring-up.
- Accept a scan once and only within its acquisition-age bound.
  Consecutive evidence means distinct board scans, even when multiple
  bus packets or control ticks carry the same scan. A new Wi-Fi
  envelope sequence proves transport freshness. Firmware must also
  prove the enclosed contact scan advanced.
- Require a conservative support polygon for the current body pose
  and fresh receiving contacts throughout a pending transfer. A
  stale, missing, or contradictory receiving observation cancels
  release permission for the pending transfer. The controller keeps
  the last approved stance targets while reassessing support, subject
  to the existing safety supervisor and lease limits.
- Observe an opening edge after an approved lift and a new debounced
  closing edge during descent. A switch already closed before descent
  cannot complete a new touchdown. Whole-body tilt or current anomalies
  can veto progression. Independent per-foot load sensing or a
  separately validated contact-only policy is required before
  authorizing a coordinated three-foot release.

The wired state payload currently carries six contact bits, voltage,
current, and command-echo angles. It has no per-switch health or
contact acquisition identity. The asynchronous bridge bounds the age
of the envelope, which is useful for transport but cannot fill those
missing fields. The first implementation should publish contact
evidence in observation mode. Its replay matrix should include scan
repeats, scan gaps at release, a stuck-closed donor, one disconnected
receiver, a new closure after confirmed flight, and transport recovery.
This batch defines the evidence and its failure behavior.

### Cancel an ordinary WAVE departure when its support window is spent

The mixed route had one unapproved departure in the two coordinated
TRIPOD-to-WAVE bouts. At 53.870 s, the ordinary phase crossed the end
of the stability hold. The controller selected swing for R1 with
2.195 N still on it and a negative support margin. R1 stayed on the
ground through the scored middle of that slot. The earlier
RIPPLE-to-WAVE blend also has a separate L1 departure past its
phase-limited hold. Extending every hold in both entry paths changed
that earlier bout and regressed the established falling-height replay.

The coordinated TRIPOD-to-WAVE entry now keeps an unissued ordinary
departure pending when its phase-limited hold ends with lift still
denied. The pending foot retains stance. A live support approval can
release it while enough of the original slot remains for the existing
actuator response and travel budget. Once the budget is spent, the
request is cancelled and the foot stays in stance for the rest of
that scheduled slot. A fitted step that already owns a foot keeps
its own deadline. Keeping the ordinary hold without this expiry
decision let the delayed R1 request feed a new reservation and led
to a later fusion stop.

The retained replay records R1 waiting at 53.870 s and cancelling
at 53.940 s. Its issued targets remain in stance, and no ordinary
departure uses a denied vote in either coordinated WAVE bout. The
qualifier checks the issued target at the wait and cancel markers
and reports any unapproved departure separately. The cancelled
slot remains a clearance miss under the existing aggregate gate.

The diagonal route completes 12,700 samples with no held states or
fusion stop. It scores 290/294 swings and collects 72.08%, 83.78%,
and 97.12% on the three mixed-motion segments. The flat falling route
clears 255/255 and reproduces its previous physics digest. The
coordinated simulation screen remains the scope of the change.
The paced replay reproduces the full physics digest and the same
release actions. Moving the third WAVE entry one control tick
earlier or later both verify the cancellation, with zero
unapproved departures. The earlier replay clears 285/288 and
the later one clears 288/291. Seven named control replays and
four focused CTests pass.

The remaining misses need an execution-side diagnosis. R3's next
ordinary TRIPOD swing issues a target about 31 mm above its support
reference but the physical foot remains in contact, starting at
5.52 N. On the fitted WAVE steps, the R2 fit predicts 3.54 mm and
measures only 0.052 mm with nearly constant chassis height. The
L3 fit predicts 7.20 mm and measures 1.68 mm while the body drops
about 10 mm over the step. These cases separate actuator tracking
and support-frame movement from release authorization. L1 also
stays planted in one scheduled WAVE slot.

Experiment data are under /var/tmp/hexapod-wave-release-owner-XDBkGe.

### Lift before translating after a measured TRIPOD handback

The first ordinary R3 departure after the measured group handback began
at 5.52 N. Its first target moved 45.3 mm from the last issued target,
mostly along the ground, while the issued foot was still carrying
preload. The support checker authorized the lift, but the ground contact
persisted through the middle of the swing.

The exchange now records which feet have reloaded at the end of the
measured handback. For one gait cycle, an authorized ordinary ascent on
one of those feet follows the requested world-up rise from the last
issued toe position while the foot is loaded. Horizontal swing
placement resumes on unload or at the end of ascent. The joint slew
limits, support vote, and owned fitted trajectories still apply. The
evidence expires and is discarded on leaving TRIPOD.

On the mixed diagonal replay, R3 now clears 22.8 mm. The full replay
completes 12,700 samples and clears 292/294 swings, up from 290/294.
All three mixed-motion segments pass their progress gates. The flat
falling-height control clears 255/255. Ten neighboring controls pass,
including two raised supports, a 5 ms entry shift, and the stop and
reversal cases. Paced and unpaced runs produce the same physics digest,
progress, and release actions. The focused TRIPOD test covers expiry,
missing raw load evidence at handback, and clearing on gait change.
Nine focused CTests pass.

The remaining mixed-route misses differ. R1's first WAVE request at
53.720 s is cancelled after its already-pending support vote fails to
recover in time for the slot. R3's ordinary TRIPOD swing at 55.430 s is
authorized and starts at 5.08 N, but clears only 0.889 mm against the
unchanged 1 mm gate.

In the late R3 investigation, applying only the world-up projection to
that release reduced clearance to 0.121 mm. Adding a ground-referenced
lift floor shortened middle contact by 20 ms but still cleared only
0.778 mm. Holding the outgoing 120 mm height request through the
opening swing produced 11.8 mm of clearance with the same actuator
limits and authorized opening. The diagnostic with delayed lowering
split the progress segment in the scenario and did not pass its
progress gate. These experiments isolate the body-height overlap
without changing the retained route or its gates.

At the second TRIPOD-to-WAVE transition, three outgoing feet remain
in flight after the new gait has been requested. Waiting for measured
touchdown with the existing phase produced additional partial swings
(291/297). Restarting the WAVE blend from stance removed the original
two misses but introduced two short WAVE swings (293/295). Seeding the
new phase with the lightest loaded foot stopped the run on a fusion
velocity violation. Carrying the previous motion command through the
wait instead led to a fitted landing timeout at 55.305 s. These
transition experiments were rejected.

The independent RIPPLE-to-WAVE timing miss also remains open. Extending
its release clock regressed the flat control. Applying the ordinary
wait-and-cancel rule to that blend broke fitted handbacks in both
controls. Both candidates were rejected. The next change needs to
preserve the outgoing swing owner and plan any incoming swing against a
fresh measured support set with enough time for the issued trajectory.

The strict two-fitted-return contention replay still takes an ordinary
second return. Raised-support and changed-motion variants did not
produce a second fitted return while preserving the control gates.
The ordinary second return remains a valid outcome; the strict test
still needs a fixture with a genuine second measured support conflict.

Traces and result JSON are under /var/tmp/hexapod-motion-close-xl1SqE.

### Defer a posture drop through the opening TRIPOD swing

The simulation-only return path now stages a lower body-height request
when a coordinated WAVE bout ends without a recent contact-referenced
fitted landing. The temporary reference is bounded by both the
outgoing height request and the measured chassis height. It lasts for
one outgoing swing duration, capped by the existing fitted swing
limit. Fresh matching physics contact evidence, usable pose, and
normal safety authority remain required. The original lower height
takes effect at expiry through the existing shaping. A lost sample
or mode change clears the hold.

The unchanged mixed scenario now clears 293/294 swings. The late R3
swing clears 11.9 mm, and contact during its scored middle drops from
100 to 35 ms. The final diagonal TRIPOD segment collects 101.7% of
its command. All 12,700 physics steps are usable. The only failed
gate is swing clearance on the cancelled R1 slot when entering WAVE.
The first WAVE handoff and the flat falling-height replay keep their
previous behaviour.

The two height-only diagnostics at the earlier TRIPOD-to-WAVE change
kept the outgoing 110 mm height, either permanently for that bout or
until 53.900 s. Both still cancelled the first R1 slot. Held height can
help a loaded foot complete an authorized lift, as it did for late R3.
It cannot create the missing support feet that would authorize R1.

Eleven neighboring replays pass. Moving the final WAVE-to-TRIPOD
request by one control tick in either direction preserves 293/294.
The late R3 clearance is 10.3 mm at −5 ms and 4.09 mm at +5 ms.
All nine focused CTests pass. The paced run matches the unpaced
physics digest, progress, and support decisions. The strict contention
replay clears 258/258 and still fails the two-extended-return gate.

For the remaining cancelled WAVE slot, only two other feet are
confirmed in stance at 53.765 s. The measured support decision for R1
turns positive around 53.895 s, roughly 80 ms after cancellation.
Holding the donor and asking the existing fitter to rebook after the
clock expires does not solve this sequence. The first resumed command
came 275 ms after the scheduled swing began. A later fitted booking
crossed the following gait handoff, missed lift, and was followed by
a fusion stop. The retry candidate is removed.

The next transition experiment should track the already-issued swing
feet individually through loaded landing, and offer a fresh WAVE
departure only when its receiving group and full release-to-touchdown
budget are available. The old per-foot phase remains useful for
observing completed steps. A new departure needs its own admission and
deadline so a late request cannot claim the next gait's support.
Keep the independent RIPPLE expiry and the strict two-return fixture
visible while testing this change.

At 53.900 s, the existing WAVE preview already sees the next donor,
R3, competing for the same receiving tripod. That forecast needs
345 ms of support and gives 100 ms under measured velocity. The
half-planar shadow gives 460 ms with the same receiver set. This is
a separate constraint from the R1 authorization. Evaluate any fresh
departure with the receiving group's reachable support horizon under
the issued chassis command as well as two consecutive loaded
contacts. Forecasts computed under a slower hypothetical command
cannot authorize a lift while the full command is still issued.

Two command-level checks halved the translation request for the
first 400 ms of that WAVE bout, with either full or half yaw. Both
kept the R1 cancellation. Translation-only yielded 293/295 and the
combined change yielded 289/294. Neither supports a blanket speed
reduction on entry. The horizon improvement in the shadow model
starts after the receiving tripod lands, so it cannot rescue the
already spent slot.

### Measured touchdown at the incoming WAVE boundary

The mixed-route qualification now joins issued stance targets to raw
manifold contact and normal load at each incoming WAVE boundary. It
reports the outgoing legs, the first two consecutive loaded stance
samples for each, and the outgoing legs still pending at the first new
issued departure. A missing sample breaks confirmation. The existing
clearance, progress, and safety gates still score independently.

On the retained controller, the request at 53.500 s arrives while L3,
R2 and L1 are still executing the outgoing TRIPOD swing. L2 receives the
first new swing command at 53.850 s. R2 and L1 are still pending at that
point. On the earlier RIPPLE transition, L1 receives its first new
command at 30.245 s while R3 and L2 are pending.

A bounded prototype let the outgoing TRIPOD feet keep their schedule
until loaded stance, suppressed other departures, then waited for the
new WAVE blend to produce a complete slot. The three measured landings
finish by 53.900 s. The new R1 step starts at 54.075 s and clears 18.5 mm.
The mixed route completes at 290/291 and the flat control stays at
255/255. Moving the boundary 5 ms earlier causes a subsequent replay
stop. Moving it 5 ms later completes at 290/291.

The new mixed-route miss is the third WAVE departure, R3. Its fitted
preparation is infeasible before the ordinary swing starts. R2's
remaining stance travel is already zero at 54.300 s, and the preview
of the R3 receiving tripod falls to zero support time near release.
The ordinary swing still requests roughly 100 mm of lateral movement
from the last issued foot position. Reusing the issued stance toe and
retiming the ordinary swing raises that foot's middle clearance from
0.129 to 0.681 mm, still below the existing 1 mm gate. The complete
route then clears 293/294 with R1's opening swing resolved.

| Prototype | Mixed clearance | Outcome |
| --- | ---: | --- |
| Wait for measured touchdown and a complete slot | 290/291 | R3 miss and early neighbor abort |
| Require an independently fitted first step after touchdown | 269/271 | No initial fit before the deadline, later replay stop |
| Reduce the issued planar reference when the measured receiving tripod is short on time | 289/291 | R3 misses in WAVE and after handback |
| Preserve the outgoing swing curve during the wait | 291/294 | Three clearance misses and a later incomplete support exchange |
| Rebase the rate-limited ordinary opening swings from the issued toe | 293/294 | Third WAVE swing still misses |
| Reorder the donor and the reach-limited support under the full command | 290/291 | The alternate never covers the complete window |
| Reorder with a temporary bounded planar reference | 263/268 | An alternate is selected, then a later fitted step and replay fail |

The best alternate at 54.460 s has 300 ms of measured-motion
support and 260 ms of support under the issued command, against a
279 ms minimum. Temporarily reducing the planar reference lets the
controller swap R2 into that slot. The resulting support transfer
does not carry through the following WAVE-to-TRIPOD change. A
viable first appointment is insufficient unless its touchdown also
provides a workable following support set.

The qualification script now includes
`wave-tripod-repeated-diagonal-5-early` and
`wave-tripod-repeated-diagonal-5-late`. They move only the 53.500 s
TRIPOD-to-WAVE request and apply the same clearance and progress
gates. The retained controller completes the early case at 296/298
and stops in the late case at 262/267. The rebased prototype completes
both, at 293/294 early and 290/291 late. It still misses clearance and
reports an incomplete support exchange in the early case.

The working controller stays on the prior 293/294 mixed baseline.
The replay hashes and score match the preceding checkpoint. These
experiments call for admission of a short sequence of steps rather
than a first-slot permission alone. The next allocator needs to
check the planned landing of the first donor as part of the support
set for the subsequent departure. It should preserve sufficient
stance reach under the issued chassis command and bound the body
motion until the scheduled replants can renew that reserve. The
new contact chronology identifies both original transition boundaries
for this qualification.

Results, controller prototypes, and raw traces are under
`/var/tmp/hexapod-wave-measured-handoff-aSpW8R`.

### Two-step WAVE feasibility under the issued body command

The existing WAVE motion shadow now checks complete two-step
sequences. It seeds the first swing from the projected issued and
measured joint positions at release, fits the first flight with the
usual actuator limits, and scores each candidate landing for a
second timed swing. The first predicted landing is fixed to the
observed ground plane in each body-path forecast. The second
proposal uses only measured loaded anchors and the candidate first
landing. The receiving triangle must cover both continuation of the
measured body motion and settling toward the issued command.

Preparation and flight have separate support windows. A donor can
still help carry the body during preparation and must leave the
support set at liftoff. The second donor may prepare during the
first flight when a common triangle covers that flight without
either donor. The second lift still follows the first loaded
touchdown. The preview checks the second path's joint travel and
landing reserve as well as its polygon and workspace. Future contact
stays conditional. The live controller keeps the existing authority.

The mixed-route trial first let the outgoing TRIPOD feet finish.
It evaluated all ordered pairs of measured loaded feet across the
opening WAVE cycle, including revised order and compact first
flights. The first swing fit in 25 of the 428 sampled proposals
for the final WAVE bout. None of those first fits left a feasible
second swing. The same selection experiment was then run with a
brief body-motion pause after the measured handoff. Across 560
proposals, 19 first fits reached the second step check with the
full triangle search. The best common second support interval was
40 ms, shorter than the existing 50 ms landing reserve before any
swing time could be allocated. Allowing different preparation and
flight triangles and concurrent preparation did not produce a
complete pair.

The pause prototype clears **290/290** on the nominal route.
At 53.900 s all three outgoing feet have completed loaded stance.
L2 lifts at 54.305 s and clears 25.0 mm. The next R3 step clears
1.75 mm. WAVE collects 86.9% of the original motion command and the
flat falling-height control stays at 255/255. The 5 ms early case
clears every scored swing before a fusion velocity stop at 56.480 s.
The 5 ms late case has two clearance misses before a stop at
58.260 s. These failures are reproduced with the same thresholds.
The body-motion pause is an archived prototype.

The campaign now records pair outcomes and the longest follow-up
window in qualification JSON with the existing `--wave-motion-shadow`
option. The next model change needs to replenish stance travel
before planning the second flight, such as fitting the chassis
preparation and the first landing together. A timing change after
the support window has already shrunk cannot supply that reserve.
Keep the nominal and both ±5 ms cases together when judging the
change.

Evidence and experimental binaries are under
`/var/tmp/hexapod-wave-paired-fC9Egu`.

#### Late opportunities in the retained motion trace

The final shadow also searched the unchanged controller trace.
It found an L1-to-R2 proposal at 54.820 s in the nominal route,
with 97.5 ms and 90 ms fitted swings. The early replay finds a
different order, R2-to-L1, from 54.935 s onward. The late replay has
no feasible pair in that final WAVE bout. These forecasts come
after the original R1 slot has expired. They expose late support
opportunities and cannot repair that earlier departure.

A test-local execution attempt sent the nominal and early offers
to the existing WAVE load-transfer and joint fitter. Only an
observed first loaded landing could request the second donor.
Neither first swing committed. The original live fitter reported a
293 ms bound for its alternative smoothstep path. Supplying the
preview's selected waypoints lowered the alternative smoothstep bound
to 268 ms. Neither measurement describes the selected trapezoidal
path. The replay finished at 292/294 clear nominal and 294/296 early.
The late trial repeated the retained stop and flat remained 255/255.

An exact-path re-fit at nominal booking separates the start-state
difference from the choice of path. The selected waypoints need
109.2 ms from the live issued joints and 90.0 ms from measured
joints. The shadow's prior sample estimates 108.3 ms, and the
reservation initially gives 97.5 ms. As the original reservation
continues, the required travel increases to 129.7 ms while the
available time falls to 22.5 ms. These are joint-travel bounds.
Clearance, touchdown and loaded support still require a complete fit.

The shadow report records the current-joint bound, both receiver
triples and the second release time. With the existing 50 ms
landing reserve, the nominal pair is projected to finish at 55.268 s,
47.5 ms before the next gait request. The early timing's first
apparent pair already runs 419 ms past that request. The late timing
has no complete pair in this bout. Reaching and verifying an eligible
takeoff while all required feet are loaded is the next control
problem. Waiting for the fixed reservation without changing the
stance command lets the travel deficit grow.

The diagnostic-only server reproduces the prior per-case physics
digests and progress. Flat clears 255/255. The mixed diagonal clears
293/294 nominal, 296/298 early, and 262/267 before the late stop.
Nine focused control and gait CTests pass.

#### Landing reserve carried through the reservation

The exact re-fit trial next used the current-joint rate-model requirement,
rounded to the control tick with one tick for rechecking. This gave
the same nominal L1 path a 115 ms slot, with 2.73 mm predicted
clearance. The live controller booked L1 at 54.825 s. It still held
the donor in stance through expiry, increasing the nominal misses to
three. R2 was not asked to lift.

The denied release exposed inconsistent reservation accounting.
The window had 175 ms from release to deadline. Booking and the
executor used the 50 ms landing allowance, but the pending transfer
recomputed its budget with the default 80 ms allowance. Its 95 ms
result was already below the 106.7 ms actuator check at the earliest
release. Both donor unloading and the live re-fit use that result.
Raw contact confirms L1 stayed at or above 1 N on 34 of 35 samples
between release eligibility and expiry. The other three feet had
about 29 mm of measured support margin at release eligibility.

The window now stores its booked landing reserve. Preparation and
release use that value when deciding what fits within the same
deadline; the executor receives that allowance for fitted touchdown.
The regression test covers the 115 ms booking and confirms that the
budget still becomes zero at expiry. The receiving-load check and the
two fresh observations remain required.

With the corrected budget, the test-local L1 offer reached two valid
release re-fits at 54.910 and 54.920 s. The loaded receiving triangle
was present at each. L1 carried 0.57, 2.29 and 0.76 N on those ticks
and the intervening tick. The 2.29 N rebound reset confirmation,
so the standing foot stayed down and the reservation expired. The
same prototype still clears 292/295 nominal. Its automatic pair
request is removed. A future trial needs to keep the donor unloaded
long enough for both fresh observations within the reserved support
window. That trial should fit stance load transfer and rate-limited
takeoff together and score the follow-up landing before booking.

The accounting fix on its own preserves the nominal, early and flat
physics digests. It takes the 5 ms late replay from a fusion stop at
55.840 s and 262/267 clear to a complete replay and 290/294 clear.
The repeat has the same physics digest, bookings, and progress.
All nine focused CTests pass. The four remaining clearance misses and the
incomplete WAVE exchange still fail qualification. The original
R1 cancellation also remains in the nominal case. The existing
clearance and safety limits still apply.

### Donor load, physical clearance and the return phase

The late L1 booking exposed a second stance problem. The normal
correction saturated at its existing 14 mm limit as the ordinary
stance target moved down. At the 2.29 N rebound the requested toe
was 2.27 mm below its observed support reference and the previously
issued toe was 2.20 mm below it. The three intended receivers were
still carrying 3.08, 3.78 and 6.78 N.

A simulation trial applied the normal movement limit from the
last issued toe and kept the target at observed ground while the
receivers were loaded. This passed both L1 release samples at
54.910 and 54.915 s with 0.57 and 0.54 N on the donor. L1
committed to a 110 ms swing with 3.27 mm of predicted clearance.
Although the issued toe rose nearly 6 mm, the physical toe peaked
about 0.15 mm above the plane and never confirmed flight. R2 did
not lift. Re-ranking the joint fits by predicted clearance still
produced a missed lift. Applying the same donor correction broadly
brought back the velocity stop on the late replay. The trials
remain off. Two low-load samples establish support transfer and
do not measure the free-joint response under a moving chassis.

The clearance report now distinguishes unissued slots, reservations
without a release and issued swings with insufficient clearance.
The load audit records a donor rebound alongside its requested and
issued toe position. The retained controller's early second miss
was a separate scheduling error. The WAVE-to-TRIPOD blend sent R1
backward from phase 0.001213 to 0.999589 at 55.570 s. R1 was planted,
but the normal swing path began 99.9% complete and requested
touchdown. The native handback now holds stance through that reverse
wrap. Normal forward departures and previously owned swings keep
their existing rules. The gait regression exercises a reverse wrap,
preview consistency and the return to forward departures.

| Replay | Before the reverse-wrap fix | With the fix |
| --- | ---: | ---: |
| Mixed diagonal | 293/294 | 293/294 |
| Mixed diagonal, 5 ms early | 296/298 | 293/294 |
| Mixed diagonal, 5 ms late | 290/294 | 290/294 |
| Flat falling height | 255/255 | 255/255 |
| Strict contention | 258/258, second extended return absent | 258/258, second extended return absent |

The lower early denominator includes removal of a schedule-generated
false swing and later schedule changes. The opening R1 still misses
the unchanged clearance gate. The nominal, late and flat physics
digests match the preceding controller. The late misses include two
unissued R1 slots, an R2 reservation that expires before release,
and an issued R3 swing in TRIPOD that stays too close to the ground.

The measured WAVE opening was also replayed with both the booked
landing allowance fix and the reverse-wrap fix. Waiting for the
outgoing feet to land and pausing planar motion briefly clears
290/290 on the nominal route. The early variant clears 266/266
before a stop at 56.480 s at 0.260 m/s raw planar speed. The late
variant completes at 285/287 with one WAVE reservation that does
not release, one unissued WAVE slot and an unverified TRIPOD return.
The flat case remains at 255/255. This opening stays in the
experimental binary. Without the planar pause, the early variant
also stops at excessive measured speed and the late variant
completes at 290/291.

In the early run with the pause, the raw chassis velocity changes
by 0.214 m/s over the final 55 ms. R3, L2 and R1 carry the load and
supply the net horizontal contact impulse in that direction. The
commanded planar speed is 0.05 m/s. The speed excursion is physical
in the simulation trace. The observer threshold remains unchanged.
All nine focused tests pass on the retained controller.

Using the existing stance traction correction after every WAVE
return changed prior handoffs, lost issued-start coverage and added
clearance misses. Restricting it to the TRIPOD bout following the
measured opening keeps the preceding handoffs intact. With the
opening pause, nominal and early both qualify at 293/293. The late
variant reaches the end at 291/293 and still misses the WAVE
exchange and TRIPOD return gates. Flat remains 255/255 and strict
contention remains 258/258 with the second extended return absent.

The same scoped traction without the opening pause completes the
late replay at 293/294 with clearance as its sole failure. R3's
ordinary WAVE swing begins with 3.54 N on the donor and remains
at ground level through its middle. In the corresponding
no-pause trace the normal load falls almost to zero around the
apex but the foot still does not clear the plane. This is an
issued swing with insufficient physical lift. Its scheduler and
support approval are present. The nominal and early no-pause
controls also miss clearance.

Applying the existing TRIPOD lift-first construction to the loaded
WAVE opening changes R3's Cartesian target by up to about 100 mm
in the horizontal plane during ascent. The downstream joint command
is identical through the measured apex. The existing runtime lift
priority and actuator limits are already in that path. The physical
middle clearance is unchanged at 0.026 mm for 110 ms of contact.
The late score remains 293/294. The early and nominal controls
score 292/294 and 289/292. This body-level alternative is archived.
The next opening fit needs to shape the actual issued joint ascent
and validate physical clearance before it budgets horizontal travel
and landing. The per-joint limits and loaded-foot checks still apply.

Traces, comparison binaries and JSON are under
/var/tmp/hexapod-wave-load-hold-d4ZH5m.

### Keep receiving stance height through the new WAVE swing

The R3 miss came from a loss of lift relative to the floor. The
Cartesian-to-IK trace agreed. The issued femur advanced by up to
0.020 rad per 5 ms tick, and the foot rose relative to the body.
During the first 120 ms the chassis dropped 3.4 mm, consuming the
measured rise. Peak clearance in the original replay was 0.026 mm,
with 110 ms of contact in the scored middle.

A test-local joint search predicted short-horizon motion from the
measured angles and velocities and changed the issued target within
the existing per-joint limits. R3 cleared 1.77 mm in the late replay.
The late route passed 294/294 and contact in R3's scored middle fell
to 30 ms. Nominal and early both missed R3 with the same command policy.
Extending that search until fresh clearance evidence did not pass all
three replay timings. These joint-command trials remain archived.

The retained native-simulation WAVE handoff now completes the outgoing
TRIPOD flights after a measured group return. Each outgoing foot must
provide two consecutive loaded contact observations and resume issued
stance before WAVE restarts. The ordinary stability and release checks
still govern each new lift. The controller skips partial swings from
the restart blend and keeps the height reference at least as high as
the measured chassis height captured at touchdown through the first
WAVE cycle. This reserves the actuator travel for lift while allowing
the commanded planar motion and the governor to continue. The existing
stance traction correction can carry through the following TRIPOD
return even when the WAVE steps landed through the ordinary path.

| Replay | Swings cleared | Final WAVE translation collected | Result |
| --- | ---: | ---: | --- |
| Mixed diagonal | 294/294 | 83.41% | Pass |
| Mixed diagonal, 5 ms early | 294/294 | 83.36% | Pass |
| Mixed diagonal, 5 ms late | 294/294 | 83.75% | Pass |
| Flat falling height | 255/255 | — | Pass |
| Strict contention | 258/258 | — | One of two extended returns observed |

The late R3 swing clears 4.54 mm with 20 ms of middle contact. All three
mixed routes complete 12,700 physics samples without held states. The
raw handoff audit confirms that all outgoing feet landed before the
first new issued departure in each timing. The integrated physics
digests match the test-local height-floor results. The flat replay
matches the preceding retained controller, and the paced nominal
replay matches the unpaced physics digest, measured handoffs and
progress. All nine focused control and gait tests pass. The clearance,
progress and solver gates retain their existing values.

The original strict contention fixture remains useful for detecting
a missing second extended return. Its second transition already
has receiving support when the ordinary departure is authorized.
Shifting that transition 20 or 40 ms in either direction still
exercised only the first fitted return. The 40 ms late variant also
lost measured-return verification. A 3 mm platform at the traced
R2 landing did not create a second contention or verify raised
support. The L3 platform disturbed the earlier course and the replay
stopped before the second return. The fixture and its two-return
requirement stay intact. This coverage gap is distinct from the
mixed-route clearance defect.

Experiment binaries, source patches, logs and JSON are under
/var/tmp/hexapod-wave-issued-ascent-SGoyPm.

### Reproduce the second return's support decision

The archived and current strict replays agree through the first handback.
Measured load or speed first differs at 45.545 s, 15 ms after the preceding
WAVE starts. A raw contact bit first differs at 45.565 s. The measured body
paths differ by more than 1 mm at 45.595 s. By the second return the two plants
reach different support configurations.

| Replay time | Raw support and controller decision |
| --- | --- |
| Archive 47.725 s | L3 is airborne and R2 carries 0.96 N. The support check holds L2 with a −9.34 mm clearance margin. |
| Archive 47.750 s | R3 reaches its departure while L3 is still airborne. The support check holds R3. |
| Archive 47.775 s | L3 and R2 carry 4.27 N and 5.02 N. The support check can authorize L2. |
| Current 47.760 s | L3, R2 and L1 carry 2.67 N, 1.81 N and 4.17 N. The support check authorizes ordinary L2 departure. |

The archived R3 fitted return starts at 48.005 s, reaches 19.64 mm of
clearance and confirms touchdown at 48.440 s. The current R3 ordinary release
follows the L2 selection by 15 ms. The measured-support regression in
test_tripod_support_exchange.cpp runs these four recorded observations through
the production support check. It reconstructs measured joint positions from
the recorded toes and uses the recorded fused phases and normal loads. The
existing compact-return test separately checks the issued-angle start,
rate-limited flight, support protection and two fresh loaded landing samples.
The full strict replay still requires two fitted returns and still reports one.

### Reacquire WAVE stance after a stop or reversal

The opening discards its height and direction reference when the command stops,
reverses or loses usable raw evidence. While outgoing feet are still landing,
the existing departure fence remains in force. A stop during an active opening,
or a reversal while its schedule is still blending, starts a fresh opening.
Each enabled foot supplies two consecutive loaded raw samples on issued stance
before WAVE restarts. Missing observations renew that proof without letting a
foot already issuing stance depart during the drain. The fresh stance height can
then inform the same bounded
opening hold used for the uninterrupted handoff. Coordinated WAVE steps resume
only after that support acquisition. The existing release vote still applies
at the first departure.

The three interruption cases run from the mixed diagonal route. They keep the
5 ms physics and control period and publish test telemetry at 100 Hz so the
250 ms interrupted command can be measured against the existing 90% coverage
gate. The score separately reports the cancellation tick, raw loaded pairs,
issued stance and loaded support at the first new departure.

| Interruption | Fresh stance ready | First departure | Swings cleared | Result |
| --- | ---: | ---: | ---: | --- |
| Stop during drain | 54.880 s | 55.065 s | 293/294 | R3 WAVE clearance miss |
| Stop during height hold | 55.080 s | 55.265 s | 289/291 | L2 and R3 TRIPOD clearance misses |
| Reverse during height hold | 53.975 s | 54.160 s | 294/294 | Pass |

Both stopped routes now complete all 12,920 physics samples. Before
reacquiring stance, the height-hold stop replay ended at 57.915 s when planar
speed reached 0.2575 m/s. The new reversal clears its earlier unserved L1 and
R2 slots. The remaining drain-stop R3 swing reaches only 0.055 mm in its
scored middle. After the height-hold stop, L2 and R3 receive swing commands
at 56.945 s while L3, R2 and L1 carry 2.50, 2.38 and 3.16 N. At 57.000 s, L1
has lost raw contact. At 57.030 s the group release is denied and L2 and R3
revert to stance kinematics while still scheduled to swing. Routing the
resumed TRIPOD return through the existing measured reservation path led to
unverified reservations on both stopped routes and a velocity stop in the
drain case. Applying early-contact phase suppression across WAVE also changed
the run before the interruption and missed the required opening. Applying
last-issued swing entry to every TRIPOD step ended before the interruption on
the native observation velocity limit. Those experiments were left off.
The clearance and progress thresholds are unchanged.

The contact-proof test also exercises repeated and missing sample IDs,
including missing evidence after one of the outgoing feet has already met
the load check. All nine focused CTests pass. The three uninterrupted mixed
timings and the flat replay retain their previous physics digests.

The comparison, replay logs and experiment binaries are under
/var/tmp/hexapod-wave-handoff-coverage-izIBYo.

### Preserve measured receiver stance after a stopped WAVE opening

The height-hold stop's first complete TRIPOD exchange commanded L1 to
stay planted. At 56.945 s its current stance target was 6.9 mm above
the estimated loaded toe height, and the last issued joint target put
it 15.9 mm above that height. L1's measured load dropped from 3.16 N
to 0.20 N over the next 50 ms. L1 lost raw contact, and the support
check sent R3 and L2 back to stance before either cleared.

For TRIPOD returns following a verified WAVE restart after a stop, the
existing native return-traction window also corrects raised receiving
stance targets toward observed ground. It requires a matching valid
raw contact sample, finite positive impulse and a measured joint
position. The correction is along world vertical and is limited by the
existing 14 mm extension and workspace projection. The support vote
continues to use measured contact. Ordinary stance targets already at
or below the contact height receive no correction.

| Replay | Previous | Receiver correction |
| --- | ---: | ---: |
| Stop during height hold | 289/291 | 291/291, all gates pass |
| Stop during drain | 293/294 | 290/291, original R3 WAVE drag remains |

The passing height-hold replay's final TRIPOD bout collects 98.05%
of commanded travel. The first grouped swing keeps both R3 and L2
out of stance kinematics. They clear 27.48 mm and 14.78 mm in the
scored middle. L1 still briefly loses raw contact, but this no longer
cancels the two releases. Peak penetration and the absence of held
states are unchanged on both stopped replays. The fixed-height
workspace variant adds a late L3 miss in the drain-stop replay and
was discarded. Applying the correction to every return caused an
earlier velocity stop. Using the full gait-to-gait WAVE preparation
path after a stop also added misses and was discarded. The narrower
early-touchdown guard trial produced identical physics. The remaining
R3 miss starts before the TRIPOD return at 55.645 s, with 6.01 N on
the donor and 287 ms of nominal swing remaining. It spends 120 ms
of the scored middle in contact and peaks at 0.055 mm. The next
test should check whether receiver load and actuator travel can
support the lift while there is still time to complete the swing.

The focused body-controller regression checks that the correction
leaves horizontal stance in place and withholds ground correction
for missing contact, mismatched sample IDs and non-finite load.
All ten focused CTests pass. The four uninterrupted controls, the
reversal, and the strict contention replay match their previous physics
digests. The strict replay still exercises one of two fitted returns.

Experiment logs and binaries are under /var/tmp/hexapod-tripod-receiver-Q0TSCQ.

### Check the resumed R3 release and reproduce two fitted returns

At the drain-stop departure at 55.645 s, R3 carries 6.01 N. Of the
current stance commands, only L3 and L1 have more than 1 N of raw load.
L2 is already taking 2.10 N but has yet to issue stance. The clean
height-stop R3 swing also starts heavily loaded. R2 and L2 join L1 as
verified receivers within 30 ms on that route. On the drain-stop route
the available support group changes repeatedly through the ascent.
The scorer now includes the raw loaded stance feet at each issued
departure, with their per-foot loads.

The drain-stop stance forecast asks for 301.8 ms of trapezoidal joint
travel against 286.9 ms left at release. Recomputed at release, the
nominal path needs 395.2 ms. The measured-transfer trial proposes a
group but its reachable support lasts only 20 ms, limited by R1.
The existing fitter therefore makes no R3 reservation.

| Drain-stop trial | R3 WAVE middle clearance | Full replay result |
| --- | ---: | --- |
| Retained controller | 0.055 mm | 290/291, R3 drags |
| Try a measured transfer and fit | 0.055 mm | 292/294, extra missed transfer and later L2 miss |
| Ground-referenced compact swing, prefer settled touchdown | 2.38 mm | 289/291, later L2 and L3 TRIPOD misses |
| Compact swing and broader reach projection at the TRIPOD return | Clears | 264/264 before a velocity-domain stop |
| Ground-referenced compact swing, closest feasible landing | 2.98 mm | 293/294, later R1 TRIPOD miss |

The closest landing fits the existing swing slot and keeps the nominal
horizontal landing target. Its predicted landing error is 19.2 mm.
The ground-referenced fits show that R3 can clear the floor without
changing the release vote. The fitter does not account for the effect
of the resulting stance on the following TRIPOD bout. The controller
experiments in this batch were reverted. The next controller experiment
should evaluate the fitted landing against the receiving feet's remaining
joint travel through the next departure.

#### Two fitted returns on the yaw-ramp route

The new double-exchange-yaw-ramp-contention case reproduces the
archived 340 ms yaw ramp, then returns to TRIPOD at 48.920 s. The
route includes a short planned translation pause during the ramp.
The original height-rise contention case and all score thresholds
stay in place.

| Fitted R3 return | Issued departure | Loaded touchdown | Scored middle clearance |
| --- | ---: | ---: | ---: |
| First | 39.545 s | 40.125 s | 18.76 mm |
| Second | 49.495 s | 49.970 s | 14.86 mm |

The current controller clears all 258 swings and verifies one fitted
return at each handback. Paced and unpaced runs match across 11,100
physics samples. At the second touchdown, the final two raw samples
carry 1.10 N and 1.13 N on R3. The route still misses command
progress and exercises no fitted WAVE swing or fitted WAVE touchdown.
The resumed WAVE segment collects 66.23% of its commanded translation
against the 70% requirement. This route covers the second TRIPOD
contention while retaining those qualification failures.

From the repository root, replay the recorded configuration.

~~~bash
python3 scripts/qualify_gait_handoffs.py \
  --case double-exchange-yaw-ramp-contention --output /tmp/hexapod-yaw-contention \
  --wave-support-exchange --wave-exchange-reach-shift --wave-ascent-wait \
  --wave-slot-audit --wave-motion-shadow --release-clock --shared-landing \
  --tripod-bounded-return --tripod-travel-audit --tripod-issued-start \
  --tripod-issued-start-at-ms 40735 --tripod-lift-first --tripod-entry-phase-hold \
  --tripod-return-traction --tripod-measured-return --tripod-group-return
~~~

The comparisons, traces and trial binaries are under /var/tmp/hexapod-wave-r3-transfer-yYOqdV.

### Forecast support after the resumed compact swing

The next WAVE departure uses a different tripod from the one the serial
forecast assumed. In the drain-stop replay, L1 releases at 55.920 s
with measured loads on L3, R2 and L2. R3 has raw contact but is still
issuing swing until 55.940 s. When R2 later releases, R3 has resumed
stance and is one of four loaded feet. The R3 landing forecast must
therefore distinguish the first overlapping departure from the first
departure that can actually use R3.

The first trial used the existing following-step fitter with a 50 ms
landing and confirmation reserve. R3's estimated slot before L1's
departure was 215.3 ms. Four of eight candidates reached the predicted
ground band. None preserved a feasible following support and joint
window under both measured and issued body motion.

The overlap trial allowed L1 to take a step on an independent receiving
triangle. It also evaluated the next departure, R2, using R3's
candidate landing and excluding L1's unknown new plant. At the
55.645 s cutoff the two scheduled departures are 265.3 and 534.5 ms
away. Of 27 first-step candidates, 24 reached the predicted ground band.
The forecast gave zero usable support to either following step. Both
trials left the prior stopped-replay physics unchanged. The predicted
support horizon was never used to authorize a lift.

The replay exposes a discontinuity the fixed-anchor forecast cannot
represent. The closest compact fit keeps R3's planned landing.
The first stance command at 55.940 s is then 34.2 mm away horizontally
from the last issued toe and 63.2 mm away from the measured toe. R3
moves about 31 mm horizontally between the L1 and R2 departures.
A touchdown observation alone therefore does not make the next
stance stay at the fitted landing.

The retained simulation handoff compacts an already authorized swing
only when the stance forecast and the live trapezoidal joint-rate
bound both exceed its remaining slot. Once that fit has reached its
commanded landing and the matching raw observation carries load,
the first stance command keeps the previous issued horizontal toe
position. The same stance planner then resumes normal stroke
integration. The existing release, reach and solver safety checks
continue to apply.

| Drain-stop result | Compact fit with ordinary stance entry | Compact fit preserving the issued landing |
| --- | ---: | ---: |
| R3 middle clearance | 2.98 mm | 2.98 mm |
| Horizontal target jump at R3 stance entry | 34.18 mm | 0.18 mm |
| R3 horizontal travel between L1 and R2 releases | 31.32 mm | 0.91 mm |
| Completed route | 293/294 | 294/294 |
| Final TRIPOD command progress | 100.04% | 100.59% |

The original height-hold stop remains at 291/291. Both stopped routes
finish all 12,920 physics samples without held solver states. Peak
penetration remains 1.97 mm. The qualifier records the first stance
command's horizontal errors against issued and measured positions,
together with raw contact and normal load.

The overlap forecast remains an experiment. The retained controller
changes the actual stance entry, which was the source of the
forecast's unmodelled foot movement.

All ten focused CTests pass on the final build. The height-hold
reversal, three diagonal timings, flat height-fall control and
height-rise contention replay each reproduce their previous physics
digest. Height-rise contention clears all 258 swings and still
confirms one of two fitted returns. The paced drain-stop run matches
the unpaced digest across all 12,920 samples. The paced yaw-ramp run
also matches its previous digest, with two fitted TRIPOD returns,
258/258 swings clear and 66.23% WAVE progress. The yaw-ramp route
still has no verified fitted WAVE departure or touchdown.

Trial binaries, replays and comparisons are under /var/tmp/hexapod-wave-following-fit-XYG5IL.

### Body-frame travel and yaw controls

The scenario's heading is in body coordinates. The progress gate
projects body velocity onto that requested direction. A projection
of simulator position onto a fixed world direction gave 74 mm for
the resumed WAVE interval and used a different travel definition.
The qualifier now joins controller poses and simulator velocities by
sample ID. It rotates the requested axis with the observed attitude
and integrates the issued, estimated and simulator velocities on
matching ticks. The existing 70% gate continues to use the original
telemetry score.

For the original yaw ramp, the controller estimate and simulator
travelled 99.39 and 98.98 mm over the shared 3.035 s interval. The
scenario requested 151.75 mm and the controller issued 142.74 mm
along the requested direction. The 87 matching telemetry samples
agree with the controller-trace projections. The official 66.23%
result uses the more sparsely sampled telemetry interval. The
simulator scores 65.22% over the shared ticks.

The controls fork at 45.500 s from the same preceding TRIPOD
trajectory. The held-yaw control keeps the +0.20 rad pose request
through WAVE. It preserves the original translation events, including
the brief request before the pause. The yaw-first control runs
the original yaw ramp with zero translation, waits another 500 ms
before requesting travel, and shifts the TRIPOD return and final
stand by 500 ms to preserve the 3.040 s resumed translation window.
This is a timed sequencing control. The observed chassis is still
moving in yaw at the end of the wait.

| WAVE command after the pause | Original ramp | Yaw held | Yaw first |
| --- | ---: | ---: | ---: |
| Issued along requested direction | 142.74 mm | 143.99 mm | 143.40 mm |
| Simulator travel | 98.98 mm | 112.11 mm | 112.11 mm |
| Simulator progress | 65.22% | 73.88% | 73.88% |
| Official telemetry progress | 66.23% | 74.06% | 76.71% |
| Swing clearance over full route | 258/258 | 261/261 | 261/265 |
| Verified fitted TRIPOD returns | 2 | 1 | 1 |
| Verified fitted WAVE touchdowns | 0 | 0 | 0 |

The original collects 0.55 mm against 23.02 mm issued in the first
500 ms after the pause. Holding yaw collects 10.22 mm over that
interval, with an average of 4.19 loaded stance feet against 3.31 in
the original. Letting yaw start first collects 13.71 mm with 3.54
loaded stance feet. Timing and remaining stance travel also change.
Across the opening 500 ms, the average horizontal sphere speed
during loaded stance is about 7.0, 6.6 and 8.4 mm/s, respectively.

The initial 200 ms translation attempt is a separate miss. The
original travels 13.0 mm opposite the body request and the held-yaw
control travels 5.7 mm opposite it. Yaw-first defers that initial
translation request. It recovers travel in the scored bout and still
misses four swing clearances plus the second fitted TRIPOD return.
Both alternatives remain diagnostic.

The height-rise contention trace identifies why its second fitted
return is absent. The controller selects L2 at 47.760 s. L2 has about
0.1 N of normal load and permission to lift, so it takes its ordinary
swing. R3 remains planted for 15 ms more, then issues swing with
L3, R2 and L1 carrying about 10.6 N together. There is no receiver
wait to trigger an extended return. All 258 swings clear. That
route still reports the missing second fitted return, and a fitted
return under genuine contention needs its own verified loaded
receiver and overlapping departure.

The next controller trial should coordinate body motion with the
transition's measured support and available stance travel. It should
budget translation while the outgoing feet land, then recover the
requested stroke as receiving feet are ready. Judge the original
motion route and the contention coverage together. Both controls
show that the requested speed can meet the travel fraction
with different sequencing.

The new case names reproduce the test-local controls. The original
yaw ramp, height-rise contention and passing drain-stop replay
also reproduce their previous physics digests. The three yaw
routes share the same physics trace before 45.500 s. Paced yaw-first
and height-rise runs match the unpaced physics and gate outcomes.

Replay from the repository root with the existing yaw contention
options shown above. Add `--case double-exchange-yaw-held-contention`
and `--case double-exchange-yaw-first-contention` to include both
controls. The `command_travel_audit` field is produced by
`--wave-motion-shadow`. The experiment traces are under
/var/tmp/hexapod-wave-travel-MinHJv.

### Bound WAVE entry translation by observed stance reach

The simulation trial chose the fastest of full, 75%, 50% and 25%
planar request that kept a measured receiving triangle in reach.
The forecast started from measured body velocity and retained the
measured angular rate. It checked a window covering the existing
tracking response, minimum actuator travel and landing allowance.
Only feet issuing stance with matching raw contact and more than
1 N normal load could form the triangle. The bound updated every
40 ms for the opening WAVE cycle. The live release and touchdown
checks kept their authority.

The first variant applied the bound before the command governor and
gait scheduler. The second applied it after the scheduler at the
body command and approached the requested scale over the existing
80 ms response time. Both sent a zero-translation request when the
forecast offered no feasible candidate. A third variant at the body
command used only positive feasible limits and left the original
reference in force when there was no supported candidate.

| Controller trial | Yaw-ramp contention | Mixed diagonal control |
| --- | --- | --- |
| Retained | 258/258, 66.23% resumed WAVE travel, two fitted TRIPOD returns | 294/294, pass |
| Before governor and scheduler | 259/261, 57.04% resumed WAVE travel, R3 missed lift | 234/235 before native velocity stop at 48.290 s |
| After scheduler, allow zero translation | R1 owned swing interrupted after 10 ms and WALK evidence interrupted | Owned L3 landing timeout and interrupted WALK evidence |
| After scheduler, apply only positive bounds | 257/258, 56.76% resumed WAVE travel, no fitted WAVE step | 292/297, a fitted landing unverified |

The request-limited yaw route executed all 11,100 physics samples
with no held states. It issued 100.93 mm and collected 86.10 mm
along the requested direction in the resumed WAVE window. Its
R3 receiving triangle acquired load at 46.475 s on L3, R2 and L1.
R3 and those feet met the two-sample force check at 46.500 s.
The joint-path check first fitted at 46.540 s and committed at
46.545 s, when the remaining flight allowance had fallen to
115 ms. The chosen path predicted 6.96 mm of clearance.

R3 was 2.06 mm clear of the plane at commitment and moving down.
Over the next 45 ms, the issued foot rose 10.86 mm and the physical
foot descended 1.59 mm. At the issued apex the femur and tibia
tracked 0.098 and 0.088 rad behind their commands. The planner
target and succeeding bus write matched over the observed flight.
There was one physical sample above 2 mm, at commitment, and zero
consecutive clear samples. The existing executor closed the step
as a missed lift. The failure is in getting the loaded approach
state onto the short planned swing. The tested support and rate
checks alone could not predict that response.

The next experiment should start from the captured 46.500–46.545 s
R3 states, including joint rates and the previous issued angles.
Compare the predicted physical ascent from the existing actuator
model with the observed clearance timeline. Establish the lift
response time and clearance that a candidate needs before spending
the remaining support window. Then use that result to fit the
preparation and flight together, with the existing two clear and
two loaded observations at execution. This also gives the chassis
planner a defensible window for returning to requested translation.

The pacing trials were reverted. The rebuilt server reproduces the
original yaw-ramp and passing mixed-diagonal physics digests, and
all 13 focused CTests pass. The experiment binaries, source copies,
travel reports and joint-tracking audit are under
/var/tmp/hexapod-wave-support-pace-Q6J7jj. The `r3-launch-trace.json`
packet joins 38 preparation and flight samples by lockstep ID.
Measured joint angles and rates are available during the owned swing.

### Replay R3 actuator response and test an observed-foot lift

The request-limited yaw replay recaptured the same physics digest.
The simulator cutpoint at 46.490 s contains the full model state and
contact warm starts. Its command stream records the reference and
result of every 1.667 ms physics substep. The existing cutpoint player
reconstructs the recorded collision-sphere positions. Reintegrating
the original commands from the cutpoint gives the same missed lift,
with at most 0.193 mm R3 clearance difference over the captured
flight. This is an open-loop physics replay of one transition.

The independent MG996R response used the captured joint positions
and rates, the exact issued command stream, 25 rad/s natural frequency
and the torque-speed envelope. The four position replays separate the
effect of chassis motion from the joint response. Clearance is measured
at the real time of the issued apex, 45 ms after commitment.

| R3 response reconstruction | Clearance at 45 ms | Peak after release |
| --- | ---: | ---: |
| Independent servo joints, chassis held at release pose | 3.38 mm | 7.66 mm |
| Independent servo joints, recorded chassis motion | 2.10 mm | 5.02 mm |
| Recorded joints, chassis held at release pose | 1.73 mm | 2.70 mm |
| Recorded joints and chassis motion | 0.46 mm | 1.99 mm |

The fixed-chassis prediction overstates clearance. The measured
chassis trajectory accounts for 1.28 mm of that error at the apex.
Articulated joint response accounts for another 1.64 mm in the same
moving chassis pose. At the apex the independent prediction was
about 0.014 rad above the measured femur and tibia angles. Across
the 44 available actuator trace samples through the first 75 ms,
the R3 joints stayed below 1.55 rad/s and used at most 0.0763 N·m
or 5.2% of available torque. None of those joint commands saturated.
The independent servo replay also had zero torque clips.

The first counterfactual moved the fitted waypoints earlier, while
keeping the other 15 servo commands fixed. It sampled 10 departure
times and 14 apex dwell times at the 7.48 rad/s no-load limit. This
is an actuator-envelope comparison. At the original 46.545 s departure,
the original waypoint geometry never produced two clear samples,
even with the longer dwell. Starting the same waypoint move
15–25 ms earlier produced repeatable clear and loaded pairs.
The 46.530 s start cleared at 46.545 s, peaked at 3.17 mm and
returned to loaded contact at 46.655 s. All three receivers stayed
above 3.67 N until that touchdown.

A second counterfactual constructed the waypoints from the current
measured toe and observed ground plane. It used at most 12 mm of
horizontal travel toward the preceding issued toe and sampled the
existing 8, 12 and 18 mm lift family. It kept the issued command
rate within 7.48 rad/s and retained all other servo commands. Of
270 local paths, 231 produced two clear samples and two loaded
samples after commanded arrival within the booked deadline, with
all three receivers loaded and no held physics state. These are
alternate commands from one captured plant state.

| Local 18 mm lift and 6 mm horizontal stroke, no apex dwell | 46.515 s | 46.520 s | 46.525 s |
| --- | ---: | ---: | ---: |
| Time to second clear sample | 25 ms | 20 ms | 20 ms |
| Peak clearance | 8.04 mm | 7.61 mm | 6.67 mm |
| Time to second loaded sample after arrival | 140 ms | 140 ms | 135 ms |
| Lowest receiver load until touchdown | 3.06 N | 2.20 N | 1.79 N |

The same local move at the original late departure produced two
clear samples only after 55 ms, peaked at 2.84 mm and confirmed
load after 115 ms. The measurement gives an observed lift budget
for this launch state. The early geometry creates more clearance
with a shorter ascent response, and physical landing still takes
roughly 135–140 ms. This supports offering a compact lift during
preparation while the full support window is available.

The same local replay was repeated at the configured 4 rad/s
issued-command limit. It returned 238 of 270 clear-and-loaded paths
under the same support checks. The 18 mm lift, 6 mm horizontal
request and zero dwell gave the following results.

| 4 rad/s local path | 46.520 s | 46.525 s | 46.530 s | 46.535 s |
| --- | ---: | ---: | ---: | ---: |
| Time to second clear sample | 20 ms | 20 ms | 15 ms | 10 ms |
| Peak clearance | 7.63 mm | 6.20 mm | 4.72 mm | 3.47 mm |
| Time to second loaded sample | 170 ms | 160 ms | 150 ms | 140 ms |
| Lowest receiver load | 3.17 N | 2.30 N | 2.93 N | 3.16 N |

Each candidate above physically replanted about 11 mm from its
launch position and stayed below 0.69 mm of foot penetration.
The modified servo commands honor the 4 rad/s limit. The other
15 servo streams remain byte-equivalent to the baseline command
values. The support deadline is 46.715 s, leaving 25–40 ms after the
confirmed touchdown in these four counterfactuals. The same local
path at the original 46.545 s start peaks below 2 mm with zero
dwell. The later dwell variants cannot provide meaningful additional
clearance within that release's shorter usable window.

A live simulation prototype offered the local waypoints to the
existing synchronized segment fitter once the ordinary live fit
failed. All nine release attempts were still rejected. The
prototype reproduced the original request-limited yaw failure
and the passing diagonal control exactly. The direct 18 mm/6 mm
waypoints at 46.520 s need about 376 ms under the existing
synchronized segment rules, against 145 ms available for flight.
The sampled replay only requests those waypoints through bounded
per-tick changes. Its foot clears and lands while the commanded
joint angles are still following the reference. This explains why
changing the candidate geometry alone did not make the existing
live fitter use the earlier window.

The next implementation should fit the bounded per-joint command
sequence itself, including measured starting rates, moving chassis
pose and remaining settling time. Compare it to the saved trace
before adding release authority. Keep the production two-sample
clear and loaded checks and verify the following departure after
each local landing. A single offline step cannot establish full
route progress or handback coverage.

The prototype was reverted. The restored server binary matches the
preceding verified artifact and all 13 focused CTests pass. The
cutpoint, command streams, per-tick actuator records and reports are
under /var/tmp/hexapod-r3-actuator-replay-wjAyF0.

### Fit sampled WAVE commands inside the support window

The prototype plans each issued joint command directly, with the
calibrated directional rate limit applied from the preceding command.
It builds its reference from the measured toe, the ground plane and
the bounded displacement toward the preceding issued toe. The audit
uses the recorded starting joint rates with the nominal servo model,
and advances the measured chassis attitude and vertical velocity
through the reserved window. It requires two predicted clear samples
and two near-ground samples after commanded descent. The latter
predicts settling time. Actual touchdown still requires two fresh
loaded samples from the execution observer.

The captured R3 launch was checked before the live trial. With the
recorded one-command bus delay, ten states admitted a forecast fit.
Eight cleared and landed in the full physics cutpoint replay with the
receiving loads intact. At the two latest states, 46.540 and 46.545 s,
the model forecast 5.43 and 4.72 mm of middle clearance, and the toe
never produced two clear samples. The model overstates the clearance
near the end of the usable launch window.

The live trial used the previously captured pacing configuration to
reproduce the R3 opportunity. It retained the force and support
admission checks. R3 released at 46.500 s, 45 ms earlier than the
original fit. The first confirmed physical clearance arrived after
35 ms. It peaked at 7.68 mm and verified loaded touchdown at 46.675 s.
The first stance command moved 0.037 mm horizontally relative to the
last issued swing command. The fitting change therefore completes the
formerly missed R3 step and hands the contact back to stance.

L1's following departure still fails. It starts waiting at 46.615 s
while R3 owns its swing. At R3 touchdown, the observed loaded stance
feet besides L1 are R3, L3 and R2. Relative to the nominal body COM,
their triangle is roughly 99 mm short even before the release margin
and inset are applied. R3 still carries 2.1–2.3 N during the next
20 ms. The negative support margin persists. Once R1 takes load,
the best triangle without L1 remains outside the COM by roughly
0.5–3 mm through 46.765 s. Later R2 stops being certified support.
Replaying those hulls with R3 treated as still loaded gives no
eligible triangle. The decision to hold L1 therefore matches the
observed support geometry.

The paced-plant comparison improved resumed WAVE travel from 57.04%
to 63.19% and added one verified WAVE landing. It still scored
259/261 swings and verified only the first fitted TRIPOD return.
All 11,100 physics samples completed with no held states. The mixed
diagonal control reproduced its reference digest and passed 294/294.

The retained version exposes the fitted sequence as a simulation audit.
Run the WAVE exchange with `--wave-sampled-flight-audit` and
`--wave-ascent-wait` to read `sampled_wave_flight_audit` in
`result.json`. The execution prototype and the rejected translation
pacer were removed from the runtime path. The focused test checks
the captured launch, calibrated command rate, moving-pose arrival
and rejection of an insufficient window. All 13 focused CTests
pass. With the audit enabled, the retained yaw and diagonal
replays reproduce their previous physics digests. The diagonal
audit records two sampled fits alongside the ordinary fitted
release and retains 294/294 clearance.

The next useful comparison is to reserve a support triangle for the
following donor before committing the first sampled flight. A compact
R3 landing can close its own swing while leaving L1 as a necessary
support foot. The planner needs either a different first landing
or an intermediate departure on a triangle that already carries
load. At touchdown, moving R1 about 21 mm in the horizontal plane
can provide the required 11.4 mm nominal margin with L3 and R2.
The point is reachable at the measured pose. Direct joint travel
takes at least 39.9 ms under the configured cap, while the existing
synchronized swing through an 18 mm apex would need 347 ms. A
sampled route for R1 and its receiving support window still need
verification. Test this with the full yaw route and preserve the
working stop and diagonal controls. The prototype binaries, exact
command probe and replay results are under
/var/tmp/hexapod-wave-sampled-flight-gCPxYW.

### R1 repositioning and measured support transfer to L1

The yaw-route replay starts from a captured solver state at 46.650 s,
before R3 has landed. The original command stream reproduces the R1
clearance trace within 1 nm through 46.700 s. The counterfactuals retain
the one-tick command delay, the 4 rad/s command slew limit and the
production proximal solver settings. The margin is evaluated from the
moving chassis projection and physical sole positions. Support loads are
the integrated normal impulse divided by the 5 ms sample interval.

| Replay | Result |
| --- | --- |
| Combined R1 lift and sideways motion | 0 of 216 confirmed clearance. The highest sole clearance was 1.12 mm. The issued R1 tibia target was about 0.13 rad from the measured angle at launch. |
| Vertical-first R1 motion | 34 of 81 cleared and landed. In 29 of those, L3, R2 and L1 carried the requested support throughout. R3's two loaded samples still completed at 46.670 s in all 81. |
| Release L1 after R1 lands | Six vertical-first variants produced a qualifying L3, R2 and R1 triangle. The window lasted 5–25 ms before load dropped. |
| Reserve R2 by holding its last stance command | The best case maintained the qualifying triangle for 130 ms with L1 still down. R1 moved 34.7 mm horizontally and reached 4.46 mm of clearance. |
| Release L1 with that same R2 hold | 109 of 112 cleared and landed, and every variant lost required receiver load at some point. In the representative case, R2 fell below 1 N after 40 ms despite about 18 mm of geometric margin. |
| Compensate the R2 stance target for body motion | Five variants met the measured transfer check described below. Three of 24 one-tick timing perturbations passed. |

The measured transfer check keeps the outgoing L3/R2/R1 triangle through
the first loaded L1 sample. The incoming L3/R2/L1 triangle must carry on
both consecutive loaded samples, including the confirmation sample. The
same force and margin thresholds apply to both groups. This check uses the
same two-sample confirmation as the loaded touchdown observer, with a
separate check for the incoming support geometry. It is an offline
measurement.

In the representative body-relative compensation replay, L1 clears at
46.995 s and confirms loaded touchdown at 47.090 s. It travels 21.8 mm
horizontally and clears 4.77 mm. R1 goes from 2.16 N to zero between the
two touchdown samples as L1 takes 4.47 N and then 2.51 N. The outgoing
support minimum before confirmation is 1.04 N. The incoming triangle
has 92.6 mm of chassis projection margin across both samples. Maximum
penetration is 0.27 mm and peak link angular speed is 3.60 rad/s. There
are zero held states. The largest measured step among the five transfers
is 30.1 mm. All five would fail a check requiring the outgoing triangle
to remain loaded on the confirmation sample as well.

The timing comparison shifts the R2 compensation and L1 command
independently by one 5 ms tick in three selected traces. Each nominal
trace reproduces its handoff, and only 3 of the 24 shifted traces pass.
There are zero held states in the timing comparison. A geometrically
valid receiving position is therefore achievable on this plant, while
fixed command timing gives little load reserve. The offline R2
compensation initially used body motion measured in a reference replay.
A follow-up projected only the pose and twist available at the start of
R2 compensation. It produced two verified transfers in 54 reachable
cases, with zero held states. The outgoing load minima were 1.003 N and
1.029 N. Both used 4 mm of R2 extension and landed L1 at 47.090 s.
One used half the measured twist and the other used the full twist.
This establishes a causal feed-forward example with very little load
reserve.

The next executor experiment should reserve the support feet before
launch and keep their ground-relative stance targets until measured
load transfer. The ownership change should require a confirmed
replacement triangle on the touchdown sample. The planner needs time
and joint-reach reserve for that whole interval, including R2's drift
toward the end of stance. Run the nominal yaw route and its launch-time
neighbours before the diagonal and stop controls. The causal reserve
of about 0.003–0.029 N above the load threshold is too small for using
the recorded open-loop sequence as a release policy. No runtime release
rule or gait setting changed in this batch.

The exact cutpoint, commands, replay helpers and JSON reports are under
/var/tmp/hexapod-r1-receiving-1KYS89. The most useful records are
lift-first-report.json, r2-reserve-report.json,
l1-measured-support-transfers.json, l1-transfer-timing-report.json and
l1-causal-anchor-report.json. The replay tool now offers support and
state traces for scoring the actual altered trajectory.

### Live WAVE stance reservation

The default-off simulation experiment hooks the existing fitted WAVE
executor. It reserves three stance targets before the donor lifts and
expresses those targets in the body frame from the latest pose. The
fitted executor retains authority over donor selection and timing
under the existing rate and preparation checks. The requested
stance points are screened from lift through the landing deadline.
When an issued stance target exceeds reach along that forecast, the
planner checks points between the measured contact and the issued
target. It defers the swing if it cannot keep all three anchors in
reach.

For a reserved swing, the raw simulator sample must confirm contact
and load on the selected triangle. The touchdown check uses raw
contact for the returning leg. A replacement triangle can take over
as soon as the same three feet qualify on two fresh loaded touchdown
samples. The outgoing group must carry until the first of those
samples. Missing support before confirmation enters the existing
recovery hold. The focused executor test covers a valid replacement,
loss on the first touchdown sample, a change of triangle, and a gap
between samples.

Enable the screen with the scenario runner's
`--wave-support-exchange` and `--wave-stance-reservation` options. It
requires native simulation feedback. Compare against the same
scenario settings with the reservation absent.

| Route | Reservation off | Reservation on |
| --- | --- | --- |
| Yaw ramp with contention | 258/258 for scored swings and no fitted WAVE launch. Command progress and owned touchdown gates fail. | Same plant digest and gate results. The executor never gets an eligible fitted launch. |
| Yaw ramp with translation resumed 5 ms early | Previous nominal route is the comparison. | 260/261 and no fitted launch. |
| Yaw ramp with translation resumed 5 ms late | Previous nominal route is the comparison. | No fitted launch. Native fusion stops the run before route completion. |
| Repeated diagonal | 294/294. The fitted L3 swing lands. | The reach-checked reservation launches L3 and loses support 100 ms later. |
| Stop during WAVE opening drain | 294/294 and the stop/restart gate passes. | The same L3 support loss occurs before the planned stop. The stop qualification does not pass. |

The first implementation required the prior issued target to remain in
reach and rejected the diagonal and stop launches. The measured-anchor
fallback restored those launches. Both then stopped at 45.915 s on a
loss of raw R1 contact. The anchor targets were still reachable.
R3, L2 and L1 had confirmed load on that sample, and their triangle
missed the chassis projection by about 14 mm. Testing a separate
horizontal-only hold while retaining the existing stance-height
commands also lost support, after 70 ms.

The original passing diagonal replay also had ten samples before
confirmed touchdown where its selected R3/L2/R1 group did not all
report raw contact and load. It passed the existing locomotion gates.
The experimental rule tests continuous reserved support as an
additional condition. The baseline result therefore cannot establish
that holding the same triangle should work without a different
choice of launch or support motion.

On the isolated R1-to-L1 cutpoint, a causal R2-only anchor updated
from each accepted pose and impulse sample. Four fixed-depth and
four load-feedback variants all cleared and landed L1. None retained
the required support transfer. In some cases R2 carried while L3
unloaded. The largest requested extensions also ran out of joint
reach. Responding to one foot's load alone can move the failure to
another member of the same group.

Keep the experiment opt-in. Next, test the support allocation before
release with all eligible contact feet and the body motion included
in the forecast. Screen whether the selected group can carry through
lift and whether a backup group can be established while the primary
still carries. Compare a smaller body advance during transfer and a
joint-reachable redistribution across the support feet on the same
cutpoint. Require the existing raw support proof before testing the
full yaw, diagonal and stop routes again. The yaw route also needs a
fitted launch to exercise this executor.

The route traces, same-binary comparisons and the horizontal hold
trial are in /var/tmp/hexapod-wave-stance-reservation-JILVtK. The
cutpoint feedback results are in l1-closed-feedback-report.json in
the R1 receiving replay directory above. The six focused locomotion
CTest cases pass. Production configuration has no reservation change.

### Standby support and contact evidence during flight

The repeated diagonal run was captured at 45.790 s with the normal
solver settings. Its full replay reproduces the passing route digest.
The separate yaw cutpoint preserves the sampled R3 touchdown and
the R1 repositioning from the earlier experiment. A substep replay
feeds measured chassis pose, sole clearance, normal impulse and the
final manifold flag back to the stance target calculation. The final
comparisons include one already-queued 5 ms command and the current
directional joint-rate limit.

| Cutpoint test | Diagonal | Yaw |
| --- | --- | --- |
| Brace the primary stance triangle and redistribute its vertical load | No full transfer in 49 cases. The best observed return still has six samples with no qualifying triangle. | One of 147 completes with no support gap by switching triangles. That case uses a later L1 launch and leaves the stance commands as recorded. |
| Prepare additional near-ground support feet | Two of 116 cases complete the stricter measured transfer with no held state and stay below 10 rad/s. | Six of 55 complete with no held state and stay below 10 rad/s. |
| Change the launch, standby start or floor estimate around a passing setting | One of 27 passes. | Five of 27 pass. Three of the five runs produce the same command history. |

The diagonal example that prepared L1 completes a 30.4 mm L3 step
with 8.17 mm of clearance. The original three support feet took at
least 1.75 N individually until the confirmed replacement triangle.
The successful yaw cases cover about 24–30 mm of measured L1 travel.
The best variants use the actual support of newly planted feet.
The narrow timing and floor sensitivity leaves little basis for a
fixed open-loop stance command.

The simulation executor now prepares near-ground feet that are in
stance or past mid-swing. It preserves the previously selected
primary stance and treats a standby as a candidate until two fresh
samples confirm the same triangle with its measured load and margin.
It also retains the launch sample for this test. Without that sample,
the second diagonal step stopped on its first airborne tick despite
a backup triangle having carried on both sides of liftoff.

In the first live retry, the raw support guard caught a diagonal
sample where R3 delivered 2.79 N averaged over the command interval
and its final manifold flag was off. The sole remained within
0.02 mm of the ground. Another run found the same pattern on L2,
with 4.12 N over the interval. The optional interval check allows
one near-ground, load-bearing interval to preserve an already
authorized swing. Initial lift and new support or touchdown
certification still require raw endpoint contact. A second dropout
in succession takes the existing recovery path.

With both mechanisms enabled, the repeated diagonal and stop routes
complete the fitted L3 and R1 steps at 46.020 and 46.705 s. The next
fitted R3 step encounters genuine load loss at 46.815 s. R1 delivers
0.91 N and the two standby feet each deliver 0.1 N or less. The load preview
projects the observed loading trend over one actuator response before
lifting. This lets the planner defer a departure that would
consume the last available support.

The principal cuts, Python experiments and live comparisons are in
/var/tmp/hexapod-wave-support-allocation-vgpiMd.

The load preview deferred the planned third diagonal lift. The
primary group was still inside the support polygon, but the measured
trend projected only the two middle feet above 1 N for the next
actuator response. The route then ran to completion with 287/293
clear swings. The stop route still ended early. Allowing feet
already assigned to stance to retain their ordinary stance commands
improved that comparison to 292/297 on the full diagonal route and
295/300 on the full stop route. Both retain misses. With all new
options unset, the diagonal control repeats its 294/294 result and
its exact reference digest.

A trial that reduced planar command during a reservation whenever
the measured reach forecast fell short lost support during the
first fitted swing on both routes. It was removed from the runtime
path. A separate yaw trial restored the earlier entry pacing and
sampled flight in a temporary binary. The reference reproduced the
older paced yaw digest. The backup experiment on that binary
verified one fitted L2 touchdown, then lost support during a later
R1 swing. The yaw progress gate remains open.

The later R1 miss in the full diagonal route has adequate support
but inadequate lift. Its predicted clearance was 3.63 mm. The sole
reached only 1.19 mm during the 320 ms live attempt. The cutpoint
reproduces that peak to within 0.001 mm. Two of 24 isolated upward
corrections complete both clearance and the continuous support
transfer. Both add at most 3 mm to the issued vertical target. One
clears 4.10 mm and lands after travelling 27.6 mm. Larger raises
can clear the ground but run out of time or support before landing.

A bounded apex correction on the live R1 swing raised it above 2 mm
but initially triggered a support loss at 46.555 s. Reprojection
identified an error in the new backup check. The R2/L2/L1 triangle
carried on both samples. Its margin at 46.550 s was 11.04 mm in the
tilted chassis XY slice and 15.92 mm in the gravity-horizontal plane.
The same 11.69 mm requirement applies after projection. The sampled
physical sole positions give 15.94 mm at that tick.

The backup support check now projects both measured FK and the
chassis reference onto the gravity-horizontal plane. The captured
triangle is covered by a focused test. With that correction and
the bounded apex search, the two live routes verify L3 at 46.020 s
and R1 at 46.640 s. During R1 flight the controller transfers from
R3/R2/L1 to the measured R2/L2/L1 backup. Both routes continue past
the previous support abort. The single 46.420 s deferred L2 slot
still misses clearance.

Both routes subsequently stop at 49.925 s during the TRIPOD return.
The solver stays healthy. The raw plant reaches 0.25006 m/s, beyond
the native estimator's admitted range. In the preceding interval,
L3 is scheduled to swing while still physically carrying load. Its
friction contributes about 3–4 N along the chassis motion, while
the rest of the stance opposes that motion. That is a new loaded
swing command problem after the WAVE handoff. The velocity limit
remains the same.

The next yaw replay exposed a distinct touchdown decision. R3 cleared
and returned to more than 1 N with raw contact on consecutive
samples, while L3/R2/L1 kept roughly 102 mm of support margin. A
triangle including R3 could not carry the body at that pose. The
executor was requiring such a replacement even though the old
triangle was still valid. A loaded touchdown now completes on the
same two raw samples when the existing triangle remains valid on
both. A change of support still requires two fresh samples of the
same replacement triangle. Completion does not authorize the next
lift.

A scratch TRIPOD correction removed the component of a loaded
swing target that drove the chassis faster. Applying it throughout
the route altered the preceding WAVE plant and regressed its
handoff. The event-scoped replay preserved the WAVE touchdowns and
removed the 49.925 s speed escape. The stop route completed at
288/292 clearance. The diagonal route reached 54.150 s before a
new excursion through the same estimator limit. The correction
remains a diagnostic. The next command change needs to protect a
loaded foot's horizontal target during ascent and couple that
protection to the measured release, before propulsive preload
accumulates.

The retained-support rule verified R3 touchdown at 46.685 s on the
full yaw simulation with the temporary sampled-flight binary. The
route completed all 11,100 physics samples with zero held states.
It still scores 259/261. L3 and L1 account for the missing clearance
slots, both with no swing command issued. The progress and second
extended-return gates remain open. The live diagonal and stop replays
still verify L3 and R1 before the same TRIPOD speed excursion. The
default-off comparison reproduces the 294/294 diagonal result and
the original digest. The six focused CTests pass, including the
captured gravity-plane regression and the two-sample touchdown rule.
Keep the new release and clearance paths opt-in until the full
routes qualify.

### Loaded TRIPOD swing continuity after WAVE

On the verified diagonal prefix, L3 left ordinary stance at 49.755 s.
At the first swing command, phase was 0.0046, load was about 4 N, and
the body-frame horizontal target moved 50.0 mm from the previous issued
toe. Its height was 3.0 mm below the measured toe. The scheduled lift
at this tick was below 0.001 mm. The swing curve starts at the
predicted end of a nominal stance. The previous stance had integrated
the changing body commands and ended elsewhere. This recreates a
propulsive stance stroke at the beginning of a scheduled swing.

The captured state at 49.745 s matches the live chassis position to
4 pm. With the five other leg commands held to their recorded stream,
20 of 20 gravity-horizontal hold trials lifted L3 above 2 mm. The
lowest peak speed in the following 180 ms was 0.119 m/s. The
uncorrected offline comparator used the extended command stream and
reached 0.243 m/s without lifting. The original live route crossed
0.250 m/s and stopped at 49.925 s. None of the short hold trials
verified touchdown inside the recorded evaluation window.

Holding every loaded foot until measured liftoff moved the diagonal
abort to 55.015–56.010 s. Both stop trials finished, but each still
missed WAVE clearance. A filter based on the direction of the
instantaneous chassis velocity excluded L3 from the correction at the
original departure. The friction direction relative to the evolving
motion changed sign during the subsequent loaded stroke. Other
selective hold and lift variants either stopped earlier or missed the
later WAVE transitions.

The opt-in comparison now starts the horizontal swing curve from the
last issued toe when raw contact or load persists and the nominal
start is farther away than the planned swing height. It applies only
to ordinary simulated TRIPOD releases after an owned WAVE backup
reservation. It retains the nominal swing height, landing and phase,
and uses the existing support, reach and output-rate checks. It can
be selected with `--tripod-rebase-loaded-release` alongside the
backup-reservation replay settings.

| Same-build screen | Physics samples | Swing clearance | Remaining misses |
| --- | ---: | ---: | --- |
| Repeated diagonal without rebase, same WAVE settings | 9,986 | 239/240 | Speed abort at 49.925 s |
| Repeated diagonal with rebase | 12,700 | 297/300 | WAVE slots and support exchange |
| Drain stop with rebase | 12,920 | 297/301 | WAVE slots, interruption and progress |
| Repeated diagonal with previous settings | 12,700 | 294/294 | None |

Both rebase runs peak at 0.236 m/s across the full route with zero
held solver samples. The rebase preserves the earlier verified L3
and R1 touchdowns. The repeated diagonal passes translation in
every scored interval. The drain-stop route records 67.2% on the
resumed WAVE interval and no confirmed six-foot reacquisition.

The earlier L2 slot at 46.420 s remains blocked by R1 ownership.
After R1 lands at 46.640 s, L2 has 19.1 ms until its nominal phase
wrap and no positive fitted budget after the support reserves.
On the diagonal's second WAVE bout, L3 is booked but never releases.
R3's ordinary fallback starts with a 31.8 mm horizontal jump and a
target 16.2 mm below its measured toe. Its 176 ms slot is shorter
than the shortest fitted alternative at 384 ms. Clearance needs a
different release or a longer supported interval.

The scoring output includes the target errors and raw contact flag
on the first swing command. An offline rescore of the five paired
experiments and the captured failed route gave identical swing
counts and original fields. Six focused CTests passed. The
previous-settings control reproduced the 294/294 reference digest
`9d30c3aebc1ba6a810706a04c1dd8a642d99901f3951790f61bc06ede0b7078b`.
Replays, cutpoints and diagnostics are under
`/var/tmp/hexapod-tripod-loaded-ascent-7sv2Pt`.

From the repository root, use the same WAVE settings with the rebase
option on and off. Choose a fresh output path for each run.

~~~bash
source scripts/lib/pinocchio_env.sh
python3 scripts/qualify_gait_handoffs.py \
  --case wave-tripod-repeated-diagonal --case wave-opening-stop-during-drain \
  --output /var/tmp/hexapod-wave-rebased-release \
  --keep-traces --unpaced \
  --wave-support-exchange --wave-exchange-reach-shift --wave-ascent-wait \
  --wave-slot-audit --wave-motion-shadow --wave-sampled-flight-audit \
  --release-clock --shared-landing --tripod-bounded-return --tripod-travel-audit \
  --tripod-issued-start --tripod-issued-start-at-ms 40735 \
  --tripod-lift-first --tripod-entry-phase-hold \
  --tripod-return-traction --tripod-measured-return --tripod-group-return \
  --wave-stance-reservation --wave-support-backup \
  --wave-support-interval-continuation --wave-apex-search \
  --tripod-rebase-loaded-release
~~~

### Repeated WAVE opening and restart load

With the rebase enabled, the next WAVE request arrives at 53.500 s
while L3, R2 and L1 still issue TRIPOD swing kinematics. The drain
predicate requires a completed measured-group return. This route has
an ordinary TRIPOD return. A new WAVE departure is issued at 53.520 s,
5 ms before those three feet have supplied two loaded stance samples.

A test-local comparison permits the existing drain on a subsequent
opening after an owned WAVE backup reservation. Earlier departures
are identical. On this run the drain confirms touchdown at 53.530 s
and first allows a WAVE departure at 53.740 s. Both routes finish
with zero held solver samples. The stop run recovers six loaded
feet 5 ms into STAND and passes command progress. The interruption
gate requires a stop during the old drain, which is already complete
at 53.750 s. That coverage requirement stays open.

On the resumed WAVE opening at 54.850 s, R2 and L2 are both in raw
contact. Their first loads are 0.12 and 0.11 N. Most of the load
rests on the other four feet. L2 reaches two loaded samples during
the wait. R2 is still at about 0.10 N at 55.430 s. The wait expires
and the ordinary scheduler starts a departure with four loaded feet.
The restart never confirms the six-foot proof. The diagonal route
also regresses to 293/300 clearance. The repeat-drain comparison
stays test-local.

Two test-local restart trials lower the still-pending stance targets
along gravity within the existing 14 mm touchdown-extension cap.
The depth accrues from measured load deficit and tapers after
confirmation. The two rise times are 240 and 480 ms at full deficit.
The trials use the existing reach and joint-rate limits.

| Restart preparation | Loaded restart verified | First safe departure | Later stop |
| --- | ---: | ---: | --- |
| No load preparation | No | 55.430 s | Route completes |
| 240 ms ramp | 54.950 s | 55.135 s | Speed abort at 57.270 s |
| 480 ms ramp | 55.110 s | 55.340 s | Speed abort at 56.610 s |

Each prepared restart verifies two fresh loaded samples on all six
feet and three loaded supports for the first departure. Both runs
then cross the estimator's speed domain after the final TRIPOD
handback. The fast trial begins the failing TRIPOD step with
59–91 mm horizontal command jumps on L3, R2 and L1. The slow trial
mainly pushes from the still-loaded L1 inherited WAVE swing.
Restart load preparation is therefore a positive local result.
The full variant remains unqualified and outside the runtime.

A follow-up test-local binary permits the existing TRIPOD rebase
after the new WAVE opening has independently confirmed all six feet
on restart. STAND still clears the earlier reservation state. With
the 240 ms load-preparation ramp, the original stop route completes
all 12,920 samples with zero held states, 1.62 mm peak penetration
and 0.236 m/s peak planar speed. The resumed WAVE progress passes
at 72.7%. Four planned swings still miss clearance. The official
stop still occurs after the old drain has completed.

An independent stop at 53.515 s interrupts the observed drain. That
trial cancels the old opening, completes the route with zero held
states and verifies a new loaded restart at 54.980 s. It scores
291/294 clearance and 95.9% resumed WAVE progress. The stationary
interval never supplies two simultaneous six-foot loaded samples.
By the actual first departure at 55.170 s, only R3 and L1 carry
more than 1 N outside the departing set. The interruption gate
correctly fails. The original 53.750 s case and all score limits
are preserved.

The next release change needs a current gravity-horizontal supporting
triangle after the schedule blend. The loaded pairs accumulated
during restart do not establish that the same support will still be
available at liftoff. For L2's earlier deferred slot, the scheduler
needs a feasible release interval beyond R1's reservation. Extending
the expired interval on its own supplies no support or actuator
budget.

### Verify support again at the first WAVE departure

The first departure now checks the current gravity-horizontal stance
geometry when measured restart and WAVE backup support are enabled.
Only enabled feet that issued stance, have simulated joint positions,
and carry more than 1 N in the matching raw frame are eligible.
One departing foot can use a triangle only if the same three others
qualify on two consecutive samples. Other departure candidates stay
planted. Existing stability holds can still deny release. The proof
retires when the authorized foot actually leaves stance.

The original stop replay already has this proof at 55.135 s. Its
test-local on/off comparison reproduces the same plant digest. In
the stop-during-drain perturbation at 53.515 s, the 55.170 s R1
departure has only R3 and L1 available. The check holds R1 for 10 ms
until R3, L3 and L1 qualify together. That route completes 12,967
samples with zero held states, 294/297 clearance and 92.6% resumed
WAVE progress. It still lacks the earlier simultaneous six-foot load
proof during STAND.

The chassis rises from 133.8 mm at loaded restart to 149.2 mm at the
unguarded departure. The opening height request had risen from
120 mm to 134.1 mm. Keeping the requested height in a test-local
comparison leaves four loaded supports at departure and scores
93.8% resumed progress, with 293/294 clearance. Carrying the
restart's temporary load corrections through the schedule blend
also gives a valid departure, with 89.6% resumed progress and
293/298 clearance. Both still miss the STAND proof. The release
check provides the required local protection without changing the
opening height or contact preparation.

The integrated proof reproduces both test-local plant digests.
All six focused CTests pass, including repeated samples, mismatched
triangles and gaps in the two-sample proof. The previous-settings
diagonal control again finishes 294/294 and reproduces digest
`9d30c3aebc1ba6a810706a04c1dd8a642d99901f3951790f61bc06ede0b7078b`.

Extending the test-local load-deficit preparation into the interrupted
STAND interval gives the first simultaneous six-foot proof 200 ms
after the stop. Restart confirms at 54.865 s and R1 departs at
55.075 s with a fresh R3/L3/L1 supporting triangle. The early-stop
interruption check passes. The full route finishes with zero held
states and scores 291/294 clearance, 97.4% resumed WAVE progress,
and 1.62 mm peak penetration. The original stop timing and all
gates are preserved.

The remaining clearance issues in this run separate two mechanisms.
L2 at 46.420 s still has no departure because the R1 reservation
consumes its slot. R3 at 55.625 s and L3 at 56.420 s each start within
0.1 mm of the previous issued horizontal target. Their maximum
measured middle clearance is 0.08 mm and roughly zero. The vertical
targets reach only about 6 and 4 mm above the planted reference,
while the legs are still unloading. These two swings need more
upward travel within the available support interval.

Two test-local ascent trials add up to 3 or 6 mm in the middle of
a still-grounded, authorized ordinary WAVE swing while three other
measured supports carry. Both preserve the verified interruption and
finish with zero held states. The 3 mm trial scores 290/294 and
adds a later miss. The 6 mm trial clears R3 but loses L1's later
clearance, finishing 291/294 with 85.3% resumed progress. Retain
the first-release proof. Keep the load preparation and ascent trials
in the test workspace. The next WAVE clearance change needs to
reserve enough unloading and confirmed landing time for a sequence
of departures, including the L2 slot behind R1.

Integration checks and rejected variants are under
/var/tmp/hexapod-wave-restart-support-BLPime.

### Rebook L2 after R1 lands

The qualifier now records the nearest preparation attempt behind a
skipped WAVE slot under `skipped_wave_fit_budgets`. In the reference
diagonal replay L2 is skipped at 46.660 s. The final preparation
attempt has 2.7 ms left in the nominal swing and 100 ms of forecast
support. L3's reach inset limits the support horizon. The reservation
requires 80 ms of preparation, 50 ms for loaded landing and one
5 ms control tick. The remaining executable budget is −35 ms.

At R1's loaded touchdown at 46.640 s, the normal support forecast
is 80 ms on L3, R2 and L1. Holding the measured pose, or braking
with a 40 or 80 ms time constant, yields the full 630 ms forecast
and a geometrically feasible L2 swing. The shortest candidate is
about 153 ms. A 160 ms response still runs out of reach and supplies
no fit at that pose. These are shadow predictions. The archived
replay reproduces the previous physics digest.

Keeping the missed slot open while reducing stance drive to zero or
one quarter does not preserve enough measured reach. The zero-drive
trial still drifts about 5 mm and the chassis rises about 3 mm. Both
trials fail to reserve L2 and later leave incomplete WALK traces.
The raw traces remain available for the reach comparison.

A test-local comparison moves the existing 6 mm reach correction
before booking. A late slot becomes available. With the same planar
correction and a 6 mm temporary height reduction, the measured
forecast reaches 630 ms and the planner reserves L2 at 46.660 s
with a 270 ms fitted swing and 3.27 mm predicted clearance. The
test keeps the original load and contact gates. At the first
eligible release, L2 is still carrying 2.22 N. The toe command is
at the stored ground height. Later load stays above 1 N even while
the other three feet carry, so the controller holds the departure.
The body-height change, motion brake and delayed slot are test-local.

After Ubuntu recovered, both bounded unload trials ran on the same
shifted, height-reduced test-local plant. With 3 mm of upward
preparation, L2 supplied one ready sample late in the reservation
and kept its stance. With 6 mm, the two-sample test verified release
at 46.760 s at 0.69 N. L3, R2 and L1 were the loaded receiving
triangle. The fitted swing had 205 ms plus the 50 ms landing
window.

At 46.850 s R2 lost the endpoint contact flag for one frame while
carrying 3.00 N over the interval. Its sole moved 0.033 mm vertically
and stayed near the plane. The executor switched to the confirmed
L3/R1/L1 backup. On the next frame R2 regained the contact flag and
R1 dropped below 1 N. The executor cancelled because the original
triangle had only one renewed endpoint sample. The physics trace
shows a continuous load path through the original triangle at
that boundary.

A test-local change uses the existing one-sample interval proof
before transferring to a backup. It keeps the original triangle
through 46.850 s and regains endpoint proof at 46.855 s. The step
runs to its fitted duration. L2 reaches only 0.086 mm of physical
clearance and finishes as a missed lift at 46.965 s. The command
went as high as 9.7 mm above the stored ground, with roughly
9.0 mm of vertical target error at the same sample. The release
and support changes expose a separate tracking deficit during
ascent. A repeated run of the previous-settings diagonal control
cleared 294/294 with the original physics digest after WSL recovery.

The single-frame continuity rule is retained inside the opt-in
interval-support path. A measured backup still needs two consecutive
endpoint observations. The executor transfers to it on the following
sample if the original triangle has yet to regain endpoint contact.
The tests cover both the original triangle recovering and the backup
continuing to carry load. Six focused CTests pass. On the rebuilt
server the previous-settings diagonal reproduces 294/294. The opt-in
diagonal and drain-stop controls also reproduce their exact prior
digests at 297/300 and 297/301.

Allowing the existing bounded apex correction for the observed L2
swing raises the peak physical clearance to 0.140 mm. The diagonal
route completes 12,700 samples with zero held states and 296/302
clearances. The first resumed WAVE segment drops to 60.9% of command.
The runtime records the Cartesian target, inverse-kinematic result,
final issued joint FK and simulated joint FK on the same samples.
The Cartesian, IK and issued body-height traces agree at logged
precision. The final issued toe leads the simulated toe by up to
9.04 mm and by a median 7.36 mm during the L2 interval. The chassis
also drops 2.19 mm between release and 46.900 s as it rotates.
The simulated toe stays near the ground even while its body-relative
height increases.

The free-joint sampled forecast at release predicts 3.52 mm of
middle clearance. A trial actually issues its 24 joint samples.
L2 still records a missed lift at 46.965 s, and the full route
later stops at the estimator velocity limit. Both trajectory
variants stay in the test workspace.

### Recover physical clearance on the rebooked L2 swing

A test-local correction uses the measured vertical tracking error
during supported, unloaded ascent. Cutting that correction at the
executor's 2 mm estimated clearance produced reported landings,
while the independent sphere traces reached only 1.15–1.97 mm.
The independent qualifier remained red. The WAVE qualifier now
preserves raw landing proofs when a later missing WALK trace blocks
whole-route scoring. Rescoring that failure preserves its digest
and trace-integrity failure while reporting the two independently
verified earlier landings.

Tapering the tracking correction across the existing 2–4 mm
clearance band gives two consecutive clear sphere samples. L2
reaches 2.127 mm and lands at 46.915 s, 155 ms after release.
The loaded touchdown and the other two earlier WAVE landings
verify against the raw sphere trace. The candidate retains the
existing release load, support, reach, command-rate and touchdown
gates.

Restoring stance drive over 80 ms from touchdown keeps the same L2
result. The affected WAVE interval reaches 70.6% of commanded
translation and the ensuing TRIPOD segment reaches 101.5% before
the run stops. The route ends at 51.400 s when planar speed exceeds
the 0.25 m/s estimator domain. At that point the three load-bearing
feet are in stance. Over the final 100 ms, L3 and L1 contribute
+0.129 and +0.096 N·s along chassis motion, while R2 contributes
−0.117 N·s. This differs from the earlier launch discontinuity.

A test-local extension of the existing stance traction correction
catches the 51.400 s TRIPOD surge. It applies to loaded stance
after the successful rebook as measured speed approaches the
estimator limit. The first WAVE and TRIPOD progress scores remain
70.6% and 101.5%. L2 still clears 2.127 mm and lands at 46.915 s.
The route reaches the next WAVE interval before a new velocity
abort at 54.195 s, with zero held solver states.

L3 issues stance the whole time from its held scheduled swing
through the new stance phase. At the 54.005 s phase wrap the
horizontal command jumps 105.85 mm from the previous issued
position and 112.74 mm from the measured foot. In the 100 ms before
the speed abort, L3 adds 0.367 N·s in the direction of travel.
R2 and L1 oppose it. This traces the WAVE surge to the stance
replant at phase wrap. A continuous planted foot needs to retain
its existing stance origin when the schedule wraps.

Keeping L3's stance origin through this phase wrap reduces the
105.85 mm jump to 0.369 mm in the test-local rebook. The route
completes all 12,700 samples with zero held solver states, 1.62 mm
peak penetration and 0.247 m/s peak planar speed. The affected
WAVE, TRIPOD, WAVE and TRIPOD segments reach 70.6%, 101.5%, 88.5%
and 96.0% of commanded translation. The clearance score is
294/302. Generalizing the stance-origin rule to every fresh,
loaded WAVE wrap preserves the 294/294 previous-settings diagonal
digest and improves the opt-in drain-stop clearance count by one.
It drops the opt-in diagonal to 297/303 and fails command progress.
Retain the measured consequence at L3 as evidence. Leave the broad
wrap rule out of the runtime.

### Keep departure authorization through contact loss

At 55.195 s R1 is still issuing stance in LostCandidate. By
55.200 s fusion has entered Search and the raw sole is only about
0.62 mm above the plane at zero load. The gait still denies lift.
The ordinary release gate checks the fused contact flag before it
can enter Waiting. The fall-through selects swing kinematics as
the contact status expires.

A test-local output guard retains R1's stance near the stored plane
while lift permission is absent. The route clears the unauthorized
departure gate, still completes all 12,700 samples with zero held
states, and peak planar speed falls to 0.236 m/s. The final TRIPOD
segment reaches 97.7% of commanded translation. The clearance
score stays at 294/302. The remaining gates are incomplete WAVE
steps, incomplete support exchange, unverified owned touchdown and
swing clearance. The rebooked L2 landing at 46.915 s still has
independent clearance and loaded-touchdown proof.

The later owned L2 release at 54.255 s has 105 ms for swing and
peaks at 1.187 mm. L3's much longer 440 ms slot at 55.025 s
peaks at 1.906 mm. Both miss the 2 mm physical clearance proof.
The ordinary R1 swing after the switch back to TRIPOD peaks at
0.120 mm. The variation across fitted duration and physical
clearance calls for checking ascent tracking and load during each
miss before revising the booking budget.

Replay details and individual scores are under
/var/tmp/hexapod-wave-deferred-budget-a0k9zm.

Tracing the release predicates shows why the ordinary release gate
misses R1. At that gate R1 is already deferred, the ordinary gate
skips it, and the upstream support check still reports safe.
The active step's support reservation vetoes release later in
the same tick. The resulting stance hold is interpreted through
the fused contact phase and stops generating stance kinematics
when that phase changes to Search. Two test-local changes to the
earlier ordinary gate reproduce the failing R1 departure. The
first comparison of opt-in controls omitted two existing options,
so its score changes give no evidence for or against the
departure fix. The final command boundary still has the deferred flag,
the reservation's lift veto and the previous stance origin. It
can preserve that stance without adding a support observation.

The qualifier now reports each owned swing's deadline, raw peak
clearance, time of confirmed clearance, time of confirmed loaded
contact and verification outcome. Archived replay counts and
digests agree with the existing results. A landing timeout can
therefore retain evidence of a flight without passing touchdown.

Extending the bounded ascent feedback to the later L2 reports two
raw clear samples by 54.335 s and a 3.426 mm peak. The first
loaded sample arrives at 54.410 s, on the allowed deadline. The
next loaded sample at 54.415 s falls outside the window. The
executor correctly reports a landing timeout. A stronger taper
near the clearance target also times out at 54.410 s. Both
replays produce all physics samples and later fail WALK trace
integrity. These trials remain outside the runtime.

Reallocating one 5 ms tick from apex dwell to descent on that
later release gives L2 3.195 mm of clearance and two loaded
samples by the original 54.410 s deadline. The route is again
fully scorable with zero held solver states. The overall score
falls to 288/299 and the measured TRIPOD return check fails.
Keep this as a demonstration that arrival timing can recover an
individual swing within its booked interval. Leave the trial out
of the runtime and retain the current clearance and landing gates.

The targeted departure fix requires a deferred foot, an active
stance hold and a denied lift. It retains the stance command only
with fresh simulator data, a valid measured pose and a toe within
2 mm of its stored plant plane. Three matched controls reproduce
their previous physics digests. The targeted rebook replay
reproduces the protected R1 departure and 294/302 clearance
result. The rule is retained in the opt-in support-exchange path.

The next planner change needs to assess loaded arrival and the
next support exchange before committing a corrected ascent.
The later L2 repair gains one verified landing and still costs
several clearances elsewhere. A useful comparison should hold
the release deadline constant, predict the measured toe trajectory
through two loaded samples, and score the next booked departure
with the resulting stance and body state.

| Release | Time to confirmed clearance | Clearance to loaded proof | Deadline headroom |
| --- | ---: | ---: | ---: |
| L3 at 45.815 s | 65 ms | 140 ms | 10 ms |
| R1 at 46.395 s | 135 ms | 110 ms | 120 ms |
| L2 at 46.760 s | 105 ms | 50 ms | 100 ms |
| L2 at 54.255 s with reallocated dwell | 80 ms | 75 ms | 0 ms |

The measured clearance and landing intervals vary independently.
A fixed extra lift or a fixed landing margin cannot explain the
observed deadline headroom. These measurements provide the first
reference cases for a two-stage reach and timing forecast.

The reallocation trial's remaining TRIPOD return (L1, 56.500 s)
confirms flight at 56.620 s and peaks at 2.909 mm. It reaches the
plane during descent. It carries about 0.23 N at the 56.960 s
deadline, with the original R3/L2/R1 receivers still carrying
about 12.85 N in total. It has no two-sample loaded touchdown.
The qualifier reports the separate flight and loaded-contact
times for measured TRIPOD returns as well. The original recovery
sequence now gives a concrete cross-gait scheduling case: the next
stance transfer needs to budget for load acceptance after
geometric contact.

### Shared support-exchange coordinator in shadow

WAVE and measured TRIPOD exchanges now emit a common timing record
when the existing motion shadow is enabled. WAVE records both its
booked proposal and the refit at release. The record carries the
receiving triangle, its reach horizon and limiting leg, the WAVE
braking comparison and the conditional following-step horizon when
available. It uses the fitted command and the existing free-joint
response to forecast two clear samples and the return into the
clearance band. These forecasts are distinct from measured contact
and load. The qualifier joins them to raw physics, records the first
contact after confirmed flight, and reports a provisional timing
comparison against load delays from earlier verified steps of the
same gait. Concurrent landings cannot inform one another's forecast.

The ownership audit checks command transitions with adjacent
samples. Against archived routes it identifies the 105.85 mm L3
target reset at 54.005 s and the R1 departure at 55.200 s as fusion
moves from LostCandidate to Search. The point is above the ground
by 0.623 mm at zero measured normal load. The protected R1 route
shows no such departure and its earlier L3 wrap has a 0.37 mm
target change. The audit makes the two issues visible separately
from the clearance score.

Three matched controls with the release shadow reproduce their
physics digests and 294/294, 297/300 and 297/301 clearance scores.
The rebook replays reproduce 294/302 with the retained release guard
and 288/299 with the test-local dwell reallocation. Six focused CTests
pass, including the new distinction between a returning toe and a
toe that never clears. Solver, clearance, landing and progress
criteria use the original measurements.

The first forecast has errors in both directions. On the owned
L3 swing at 55.025 s it predicts a 9.34 mm peak and loaded return
within the window under the prior timing allowance. The measured
peak is 1.91 mm with no clearance proof. On the earlier owned
L3 swing at 45.815 s it predicts clearance at 45 ms and no descent
back into the band before the deadline. That step clears at 65 ms
and verifies load at 205 ms. In the failing TRIPOD cohort at
56.500 s, L1 and its two peers all show substantial optimistic
ascent errors. Two peers accept load. L1 first touches after clear
flight at 56.765 s and still carries only 0.23 N at the deadline.
The free-joint forecast cannot authorize or veto steps at this
accuracy. It does supply a repeatable comparison for candidate
models that account for measured body motion and load.

The test-local receiver-easing probe conditions relief on two other
swing feet having completed their loaded landings. It activates
only on L1's timeout tick, when it is too late to affect the
upcoming command. The physics digest and measured outcomes are
identical. This explains why load acceptance needs its own phase
and deadline, independently of the completion of sibling feet.

Recording the forecast at booking as well as release preserves
the two diagonal control hashes. In the opt-in diagonal, the
R1 booking at 46.305 s fits and eventually lands. The R2 booking
at 47.020 s and L3 booking at 54.355 s fit the timing screen
without producing a release. Bookings and their observed transfer
actions are reported separately from flight and landing evidence.
A kinematic timing fit is only one prerequisite for an exchange.

An earlier receiver-easing probe starts when a flown foot touches
lightly during landing search and the original receiving triangle
is still loaded and geometrically valid. It eases up to 3 mm of
preload across those old supports within the existing extension
bound. In the reallocation replay L1 peaks at the same 2.91 mm and
verifies loaded touchdown at 56.890 s, 70 ms before the deadline,
at 1.03 N. All four measured TRIPOD returns verify. All 12,700
samples complete with zero held states and 288/299 clearances.

On the matched previous-settings diagonal the same change leads
to an estimator speed-domain exit at 49.835 s, following the loaded
TRIPOD return. Both other controls retain their hashes. Requiring
two adjacent contact samples before receiver easing gives L1
loaded proof at 56.885 s and 1.14 N in the target replay, with
291/302 clearances. The previous-settings diagonal still exits
the speed domain at 51.610 s. Both receiver-easing variants stay
in the test workspace. The earlier load response is effective
locally, and the handback motion remains a separate condition
for adopting it.

A separate stance-wrap comparison integrated one continuous
stance command and renewed its travel bookkeeping at the phase
wrap. The previous-settings diagonal remains 294/294. The opt-in
diagonal falls to 297/303 and fails command progress, as with
the earlier broad stance-wrap rule. Retain the tested local
release guard and defer a global wrap policy.

The next coordinator comparison should pair verified load
acceptance with a reachable handback body trajectory evaluated
from measured chassis motion. It should log the expiry and
support reserve of the current exchange and the proposed next
departure together. The targeted L1 reallocation replay and
the previous-settings diagonal exercise the beneficial and
regressing outcomes of the same load change.
The replay records are preserved under
/mnt/d/hexapod-wsl-recovery/support-coordinator-YT3bMj.

A raw contact and force join locates the two control exits after
receiver easing. In the first, L1 continues issuing swing with
14 consecutive loaded samples from 49.765 to 49.830 s, peaks
at 5.25 N and contributes about +0.45 N·s along chassis travel
while issuing swing over the final 100 ms. In the two-contact
variant, R1 runs swing over 32 consecutive loaded samples from
51.420 to 51.575 s. Its loaded swing contributes about +0.30 N·s
during the final 100 ms. These are subsequent ordinary TRIPOD
swings. The measured group return has already finished.
The ownership audit now reports consecutive loaded swing runs
independently of release authorization. The causal comparison
needs to include the first ordinary TRIPOD departure after
handback, after the new support has accepted load.

The unrestricted vertical-only ascent probe, applied while an
ordinary TRIPOD swing is still above the loaded-contact threshold,
changes the route well before the relevant handback. Both replay
variants exit the velocity domain at 22.980 s. This rejects applying
the intervention across every ordinary swing. The focused
comparison arms from an actual receiver-easing event and limits it
to the following two gait cycles.

The scoped ascent trial retains L1's verified loaded touchdown
at 56.885 s and again completes the target replay with 291/302
clearances. It extends the previous-settings control from the
51.610 s exit to 56.155 s, where the control still exceeds the
estimator speed domain. The final measured drive now comes from
R3, L2 and R1 while all three issue stance, with no sustained
loaded swing in that final interval. The scoped trial remains
experimental. A complete solution has to coordinate loaded ascent
and the subsequent stance drive under the same body motion
budget.

### Measured motion through the group handback

The test-local motion budget uses current raw chassis speed and
positive acceleration over one 40 ms servo response interval.
The preview starts scaling planar drive at a projected 0.20 m/s
and reaches zero at the existing 0.25 m/s observation bound.
The same scale limits propulsive position error on measured
loaded stance feet. The active measured group retains its own
foot commands. The comparison is limited to a WALK episode
that actually ran the receiver-easing intervention.

The raw measurements from the previous confirmed-contact trial
would signal this budget at 51.545 s, 65 ms before the velocity
exit. The corresponding first signal near the later stance-driven
exit is at 56.085 s, 70 ms before the exit. This is a causal
signal for the command comparison, with no claim that a predicted
speed proves contact or reach feasibility.

The budget keeps the L1 target's 56.885 s loaded touchdown and
all 12,700 samples of the target replay. It also completes the
previous-settings diagonal control with 12,700 samples, zero held
states, 0.236 m/s peak planar speed and every command interval
above its 70% progress gate. That control scores 290/292 and
still fails one measured return. The established previous-settings
run is 294/294, so the budget remains a test-local candidate.

The ownership audit now reports the first emitted departure after
each completed measured TRIPOD group. It includes the departing
feet's measured load, the load-bearing stance set and the observed
speed peak through the following nominal swing. The budgeted
control's first ordinary departure is at 49.600 s. L3, R2 and L1
all issue swing. L1 still carries 3.19 N and only R3 and R1 have
loaded stance endpoint contact. L2 carries 2.05 N over that
interval with the endpoint flag absent. In the previous-settings
control all three receiving feet have loaded endpoint contact at
the corresponding 49.605 s departure.

The two remaining ordinary clearance misses are L1 in this TRIPOD
slot and R3 in WAVE at 55.180 s. R3 starts the WAVE swing with
2.82 N, a 49.16 mm horizontal command change and a downward
vertical target relative to the measured foot. The cancelled
measured TRIPOD reservation is L3 at 56.575 s. Its receiving
triangle carries and the donor remains above the release load
threshold throughout the booking.

Raising the test-local L3 unloading command to as much as 6 mm
leaves the measured donor near the plane. The reservation still
expires. Relaying a full three-foot reservation after the first
group landing also fails the comparison. The control's relayed
group launches and two legs miss lift. The target replay's relayed
group expires before launch. These results keep the command and
timing changes experimental. Preserve a distinction between a
planned successor, its measured receiving supports and the
available time to unload and complete it.

A separate departure-proof trial waits at the first ordinary
TRIPOD group departure for two fresh loaded endpoint samples.
The control's release shifts from 49.600 to 49.620 s and all
three receiving stance endpoints are loaded at release. L1
still carries 3.76 N as it starts swinging. The target replay
keeps all four verified measured returns but scores 291/305.
The control exits the speed domain at 56.175 s. This comparison
shows that revalidating the receivers is necessary for the
release decision. It cannot complete donor unloading on its own.

At that final speed exit the planned translation is already
scaled to zero. L2 is still issuing swing through contact and
its target is over 70 mm behind the measured toe along travel
during the last 25 ms. The stance-only correction never reaches
that command. The next paired test applies the same tangential
budget to any measured loaded foot during this post-transfer
interval, including a foot that the schedule considers in swing.

Applying the budget at the final target for every measured loaded
foot completes both routes. The previous-settings control records
12,700 samples, zero held states, 0.236 m/s peak speed, all command
intervals above the progress gate and all measured TRIPOD returns
verified. It scores 289/293, leaving swing clearance as its only
failing gate. The L1 target replay keeps its verified touchdown at
56.885 s and its 291/305 clearance score. The broader correction
does not activate on that target replay.

The control's remaining misses all follow ordinary departures.
L3 and L1 in TRIPOD start together at 49.620 s. L3 is nearly
unloaded and its first command is displaced 59.4 mm horizontally
from the measured foot. L1 still carries 3.76 N. R1 and R3 in
WAVE start from raw contact with horizontal target errors of
71.8 mm and 54.4 mm and vertical commands below the measured toe
by 8.5 mm and 4.3 mm. The outgoing-foot proof needs both unloading
and a reachable ascent from the actual issued/measured pose.
The handback audit records these initial target changes alongside
the loaded receiving endpoints. Keep the all-loaded-foot budget
experimental while these clearance cases are open.

### Ordinary departure from measured load and toe pose

The clearance scorer now records the donor load on both samples
before the first swing command and the stance feet with loaded
endpoints on both samples. The 289/293 handback control reproduces
the original clearance score. L3's failed TRIPOD start has 0.61 N
then 0.74 N and three measured supports, but its first target is
59.4 mm sideways from the toe. L1 starts under about 3.76 N.
The two failed WAVE starts are loaded and issue targets below
the measured foot, even with at least three consecutive loaded
stance endpoints. The four failures exercise separate parts
of the proposed release condition.

A test-local ordinary release owner prepares against a measured
support triangle, checks that the same triangle and unloaded
donor are observed across adjacent samples, then fits a swing
within the remaining nominal slot and support horizon. It uses
per-foot ownership and a raw landing check. Applied across the
post-transfer episode, this prototype changes both routes
substantially. The control later stops at 55.105 s and the
target route at 60.150 s with estimator velocity-domain failures.
Some alternative steps land, while others expire or miss lift.
No production authority changes.

The first failed TRIPOD group exposes a more specific gap.
L3 books at 49.620 s and qualifies as unloaded at 49.625 s,
when its load is 0.405 N. It issues a fitted trajectory and
stays within 0.084 mm of the plane. The first committed target
is still roughly 16 mm sideways from the measured toe because
the final issued joints have yet to synchronize with the toe.
L1 and R2 remain in preparation and expire. A ready load
transfer does not clear the servo's existing tracking error.
The next isolated comparison holds the observed foothold
until the horizontal command catches up, spends ascent time
in the gravity direction, and waits for physical clearance
before fitting horizontal transfer and landing.

The stricter proof is a handback policy, where the outgoing
schedule depends on a named receiving triangle. On the 294/294
previous-settings control, only 45 swings start with both the
donor unloaded on adjacent samples and at least three adjacent
loaded stance endpoints. Many successful ordinary swings use a
different contact sequence. A global release veto would change
most of that established gait.

The isolated measured-ascent comparison completes both routes.
It scores 290/294 on the control and 287/302 on the L1 target
route. L3's preparation reduces its horizontal command mismatch
below 1 mm, but its donor load rises again while it waits and
the booking expires. The later R1 ascent is unloaded but peaks
at 1.986 mm of raw clearance. L1 in the target route eventually
provides two clear samples at 57.920 s. The clearance arrives
after the remaining support budget is too short for a transfer
and loaded landing. All three boundaries are observable in
the same phase sequence.

The earlier TRIPOD handback preparation trial reduces L3's
initial horizontal error from 59.4 to 25.5 mm, and L1 starts
close to the observed XY while still carrying 2.88 N. Neither
clears. The control completes at 286/291 with later WAVE
exchange failures. The target completes at 291/302. This keeps
early preparation as a measured lever and leaves controller
authority unchanged.

An isolated WAVE trial corrects the downward R3 launch from the
measured foothold. Its raw middle clearance rises from roughly
0.008 mm to 0.32 mm. The same four clearance cases remain in
the control at 292/296 and the L1 target replay keeps the
previous physics digest. Initial direction explains part of
the miss. Tracking and the remaining support horizon still
limit flight.

The L1 attribution replay reproduces its physics digest with
joint telemetry. From 57.650 through 57.875 s the Cartesian
height, IK height and final issued height agree at logged
precision. The height error grows from roughly 15.5 to
39.4 mm over that interval. At 57.920 s the final issued toe
is 59.5 mm above the measured body-relative toe. There is
about 5 mm of final rate clipping at that late sample. The
femur error is 0.312 rad and tibia error is 0.142 rad. The
physical response dominates the error while the ascent still
has time. A narrower departure policy can use this measured
response when arranging the next reservation.

The simulator actuator-capacity capture reproduces the same
physics digest. Across 73 healthy observations from 57.575 to
57.935 s, none of the L1 actuators saturates. Peak applied
torque as a fraction of availability is 3.7% coxa, 8.2% femur
and 1.9% tibia. At 57.925 s the femur applies 0.095 N·m of
1.162 N·m available, with 0.287 rad error and 1.57 rad/s
joint speed. The foot is clear by 3.28 mm at that point.
Together with the issued-height trace, this locates most of
the delay in the simulated joint response during coupled body
motion. The motor torque-speed envelope has headroom throughout
this ascent. This result supports investigating the effective
load and closed-loop tracking response before booking a faster
ascent or adding more lift to the reference.

All trials preserve the scoring limits, and the new release
telemetry is observational. Replays, probe sources and the
attribution traces are preserved under
/mnt/d/hexapod-wsl-recovery/support-coordinator-YT3bMj.

### Measured ascent time and the receiving support deadline

The instrumented previous-settings diagonal replay scores 294/294
and reproduces physics digest
9d30c3aebc1ba6a810706a04c1dd8a642d99901f3951790f61bc06ede0b7078b.
The measured-ascent comparison keeps digest
f0d309c34fc0d3d6c4216c09c744f4585f32f370decdb9f05430a624ea044cdc
with the new support trace enabled.

The offline [ascent audit](../scripts/audit_handoff_ascent.py)
verifies the physics digest and joins normal load, direct clearance,
body height, issued and measured joint angles, body-frame tracking
error, and applied torque against availability. Motor torque at a
sample is from the preceding physics substep. The audit uses two
consecutive clear non-contact samples at 2 mm and the existing
two-sample loaded landing proof. It compares 4 successful measured
TRIPOD transfers in the reference and 4 in the comparison, with
WAVE reported separately because its landing windows differ.

| Measure | Reference TRIPOD | Comparison TRIPOD | Expired L1 ascent |
| --- | ---: | ---: | ---: |
| Ascent to confirmed clearance | 90–125 ms | 85–120 ms | 340 ms |
| Confirmed clearance to loaded return | 200–330 ms | 240–285 ms | none |
| L1 successful ascent on comparison route | | 115 and 120 ms | |

At 40 ms a linear clearance-rate projection plus the reference
330 ms return reserve would flag all 8 successful transfers.
Feet often remain close to the plane and then accelerate upward.
Even the fixed return reserve alone exceeds the time from
clearance to completion of 5 of those transfers. The measured
TRIPOD logs do not always contain the deadline at commitment.
Those comparisons use the actual episode end and are retrospective.

The 125 ms reference ascent maximum flags L1 at 130 ms, 220 ms
before the old expiry. The live booking has 324 ms left then.
No comparison-route verified TRIPOD ascent exceeds 125 ms.
The sample is small, and a long ascent can still land by using a
shorter transfer, so these findings support an observation and
do not qualify a duration cutoff.

The support trace explains where the runway actually goes. L1
starts at 57.580 s with the R3/L2/R1 receiving triangle and
454 ms of predicted support, enough to plan at that instant.
After 210 ms, predicted support is 120 ms and the fit has
35 ms once it reserves the landing phase and control sample.
At 215 ms there is no qualifying triangle for one sample.
The same triangle reappears with only 100 ms. The ascent remains
unfit from there, although the phase clock has more than 230 ms
left. At the second clear sample, the booking has 114 ms left
and the predicted support window is zero. The ascent goal has
already nearly reached its 18 mm reference before the support
window closes, with no actuator saturation. A scheduler that
reserves from gait phase alone overstates how much motion can
still be completed.

A test-local recovery returns the uncommitted donor toward its
measured plant position when two adjacent samples with the same
receiving set have no viable transfer and landing window. It
does not change a committed flight. On the target route it retires
the L1 ascent at 57.805 s rather than 57.930 s. The first observed
pair of loaded samples moves from 58.240 s to 58.235 s. Returning
the target 125 ms earlier supplies only 5 ms of earlier physical
support in this replay. The target improves from 287/302 to
288/302, with the same failed gates. The previous-settings route
scores 294/297 versus 294/294. Both finish without held samples.
The recovery variant stays test-local.

A second observation-only replay attributes the lost window to the
L2 receiving foot reaching its kinematic planning inset under the
current body motion. The physics digest is unchanged. With the
same measured pose and planted feet, zero projected horizontal
body velocity keeps the forecast open through the remaining
booking at the 210 ms sample. The existing decaying-motion
forecast also keeps it open then.

| Time since ascent | Current motion | No horizontal motion | Decaying motion |
| --- | ---: | ---: | ---: |
| 175 ms | 260 ms | 279 ms | 279 ms |
| 210 ms | 120 ms | 244 ms | 244 ms |
| 290 ms | 20 ms | 164 ms | 120 ms |
| 340 ms, raw clearance confirmed | 0 ms | 114 ms | 0 ms |
| 350 ms, expiry | 0 ms | 0 ms | 0 ms |

The forecasts reuse the same triangle and contact observations at
each sample. They are a geometry comparison, with no change to
the simulated body command. By 350 ms L2 is already at the inset.
The useful lever is to conserve the specific receiving foot's
reach before that happens. Applying a faster abort after the
runway disappears gains almost no load time.

For the next replay, let the motion coordinator test a reduced
planar command over the booked ascent, transfer and loaded landing.
Choose the smallest reduction that keeps the measured receiving
triangle viable over the fitted remaining trajectory. Check the
command response and body progress as well as the geometry
forecast. If no command and feasible flight fit the interval,
keep the toe planted before starting the ascent and schedule the
next handoff. Limit the comparison to active handback ownership
and keep the ordinary WAVE/TRIPOD and loaded-landing gates.

Reproduce the audit with the reference capture first and the
target capture second, using their result and compressed traces.

    python3 scripts/audit_handoff_ascent.py REFERENCE_CAPTURE TARGET_CAPTURE

The reports are in
/mnt/d/hexapod-wsl-recovery/support-coordinator-YT3bMj/response-reservation.
The early-plant and horizon-attribution variants and their route
scores are in subdirectories there. No production controller or
qualification threshold was edited in this batch.

### Closed-loop planar reservation during an ordinary release

The test-local owner projects the current receiving triangle from
its measured anchors through the remaining reservation. It tests
100%, 75%, 50%, 25%, then zero of the planar demand and uses the
largest tested demand that preserves the reach and hull checks.
The forecast starts at the measured body velocity and uses the
existing 80 ms command response. Height and angular demand are
unchanged. The original two-sample support and unload proof still
authorizes ascent. The projection can defer an unfit start.
If a forecast becomes infeasible after ascent starts, the screen
supplies no new reservation and the original executor handles
the expiry. This is a gap in active ownership, especially when
falling back to the unrestricted planar demand.

The screen-off target replay reproduces digest
f0d309c34fc0d3d6c4216c09c744f4585f32f370decdb9f05430a624ea044cdc.
The screen-off comparison uses the same measured-ascent prototype,
which already misses clearance. The separate previous-settings
reference scores 294/294.

| Test-local settings | Target clearance | Comparison clearance | Target final TRIPOD progress |
| --- | ---: | ---: | ---: |
| Measured ascent, motion screen off | 287/302 | 290/294 | 91.17% |
| Planar demand screen | 287/302 | 295/299 | 90.62% |
| Planar demand screen with stance-error removal | 288/302 | 298/300 | 90.69% |
| Planar demand screen with bounded stance correction | 288/302 | 294/303 | 90.20% |

The demand screen selects a reduction on 67 of its 73 reservation
samples. The chassis moves 8.73 mm from L1 ascent to expiry,
down from 16.26 mm. It reaches 80 ms of support at expiry instead
of zero, and first falls below the support requirement at 280 ms
instead of 215 ms. L1 peaks at 1.16 mm without confirmed clearance.
The screen predicts more braking than the plant executes. At
300 ms the internal command forecast covers the 154 ms booking
while the measured-twist forecast covers 100 ms and the physical
body is still moving at about 88 mm/s. The saved reach does not
produce a flight on its own.

A second comparison additionally removes part of the measured
horizontal position error that pushes the loaded stance feet
along chassis travel, while carrying the vertical target through
the adjustment. That change can be as large as 15.9 mm in one
sample. R3's manifold-contact endpoint drops for a sample 10 ms
after L1 starts. L1 reaches two clear samples at 115 ms, but the
same receiving triangle then has only 60 ms of predicted support
against a 339 ms nominal budget. L2 is reach-limiting. The fitted
transfer cannot start. At this sample, the chassis is 2.3 mm
higher than in the demand-only comparison. A horizontal target
change can alter the chassis height and contact forces through
the stance geometry. The route completes, and the comparison
also introduces progress misses at 67.96% and 67.82% against 70%.

The third comparison caps the stance correction at the measured
planar distance traveled in one sample, weighted by the same
demand reduction. The largest requested correction in the target
is 0.342 mm. L1 peaks at 1.54 mm and the measured support window
ends at 60 ms. The control loses more clearance and one TRIPOD
interval falls to 66.44% progress. Bounding the correction removes
the large command jump and still fails to preserve the coupled
ascent and landing.

All nine replays complete 12,700 physics samples each and report
only Healthy or RecoveredRetry. All six focused CTests pass.
The three planar variants stay test-local. Sources, raw traces
and the machine-readable comparison are under
/mnt/d/hexapod-wsl-recovery/support-coordinator-YT3bMj/response-reservation,
with metrics in planar-episode-metrics.json.

The remaining design gap is ownership of the body path and the
loaded receiving contacts through the same handoff. The next
comparison can extend the measured support exchange to prepare
the receiving feet and set a bounded body pose trajectory before
authorizing the donor. Use issued joint positions to carry preload
into that trajectory. Check measured height, planar motion and
receiving load together during execution. Require an explicit
loaded-touchdown handback or a supported reason to replan if the
measured trajectory leaves the reservation. A command reduction
by itself cannot establish that future support.

### Give the follow-on TRIPOD exchange ownership before release

This experiment starts from the loaded-foot handback variant
(291/305 on the target). It removes the independent ordinary
ascent trial from the comparison and extends the existing measured
TRIPOD group coordinator. Once a measured group completes and
hands back with load, its next scheduled departure can acquire
one additional reservation in the existing post-load window. The
coordinator owns all six targets while the three receivers take
load. It captures their world anchors and carries preload from
issued FK. A fitted flight still requires two fresh samples of
loaded receiving support and unloaded outgoing feet.

The body-pose comparison captures the measured pose and twist at
booking and integrates a decaying body velocity over the existing
80 ms support-response interval. It expresses the receiver anchors
through that pose, keeping the normal component of the existing
preload controller and using the current stance reach and slew
limits. This is one reference for the receiving feet and body in
the same reservation.

| Test-local comparison | Target clearance | Control clearance | Follow-on group result |
| --- | ---: | ---: | --- |
| Follow-on off | 291/305 | 289/293 | Ordinary departure |
| Group ownership at phase edge | 270/284 | 289/293 | Cancelled before lift, then velocity-domain stop |
| Group ownership with reserved body pose | 284/302 | 289/293 | Unload proof reached, no reachable flight |
| Earlier booking using overridden phase | 284/302 | 287/288 | Booked during prior handback, no flight |
| Earlier booking using natural phase and raw planted receivers | 284/299 | 289/293 | Unload proof 130 ms earlier, L2 still limits flight |

The off target reproduces the archived physics digest
97d2d7fc5bdd66b8d124ea6427da099e18a8dccc05b6f4b312f3a07ef53a42d9.
The two phase-edge controls reproduce the loaded-budget control
digest 277ce0c23b7b742a97de631bc65709518c5477a5d68dec17d4e5f98b4b9da7e5.
At 57.495 s the target books L3/R2/L1 against R3/L2/R1. The
incoming loads start at 0.62, 0.65 and 3.64 N. All three carry
more than 1 N for 44 of 52 samples before cancellation.
Ownership alone gives a single qualifying unload sample. It
cancels at 57.750 s and then reaches the existing velocity-domain
stop without a held physics sample.

The reserved pose reaches two ready samples at 57.705 s. L3
then carries 0.91 N and the other outgoing feet are unloaded.
L2 limits the fixed-anchor forecast to zero at the first
fitted-flight attempt.
The body moves up to 22.6 mm horizontally during preparation
and body height ranges from 104.7 to 113.9 mm. This version
finishes the route. The position correction by itself does not
keep the body inside the reserved geometry while load transfers.

The initial earlier-booking trial picked up an artificial stance
phase set near the duty boundary during the previous handoff.
It started at 56.975 s with zero predicted lead, which is neither
the intended departure nor evidence that an earlier preparation
window is infeasible. The corrected trial uses phase before the
coordinator overrides, rejects zero-lead bookings, and admits
feet near the end of their scheduled swings when their raw
contacts are already planted. Their measured load must still
qualify before any lift.

The corrected earlier booking starts at 57.470 s, 25 ms before
the baseline departure. The scheduler predicts about 20 ms of
lead from that sample. Raw contacts and terminal swing phase
prevent booking the full 80 ms early. The receivers carry load
on 50 of 56 preparation samples. Two consecutive unload samples
arrive at 57.575 s, 130 ms earlier than with phase-edge capture.
The fixed-anchor support horizon is still zero at the first
fit. The corrected control preserves its exact physics digest.

The reach attribution repeats the same physics digest and compares
the fixed anchors, measured foot FK and last issued FK. At the
first fit, L2's measured toe is 15.7 mm from its booked point, with
2.38 mm remaining inside the inset. The issued L2 point is
already at the inset. Replanning from the fresh measured pose
provides only 80 ms of support, less than the existing 80 ms
landing reserve plus one control tick before budgeting any flight.
Later both measured and reserved geometry run out of reach.
A fresh measurement alone cannot supply a viable reservation.

The raw physics trace confirms L2's toe sphere moved 15.8 mm
horizontally between booking and the first fit. Its initial
normal load was 0.45 N, and it was carrying 4.54 N at the fit.
The capture represents a touching foot whose world position still
changes as it takes load. This accounts for the mismatch between
the fixed anchor and the measured foot. It also leaves little
reach even if the planner updates the anchor later.

A prospective body-centering comparison calls the existing
reach-shift helper on the estimated settled pose at booking.
The helper returns a zero shift. The target keeps the exact
natural-phase physics digest, so this replay does not test
the effect of an issued shift.

A follow-up tries the same reach-shift helper once from the live
pose during preparation, while the reserved anchors are still
inside the inset. At 57.485 s it requests a 7 mm planar
correction, blended with the captured body velocity and existing
stance limits. The first fit is at 57.580 s, with 100 ms from
the measured toe positions and zero from the fixed anchors.
L2's issued point remains at the inset. The 100 ms leaves
15 ms for a fitted flight after landing and the control tick.
This comparison still cancels the group and scores 283/299
on the target. The control retains the prior 289/293 and exact
physics digest.

The qualifier now reports how many flight samples lost at least
one booked receiver's raw manifold endpoint or load above 1 N.
It also records the longest consecutive gap and its per-leg
counts. This is observational. Both archived baseline digests
and their previous qualification decisions reproduce. A synthetic
trace confirms that an observed receiver gap is reported even
when the existing endpoint proofs both pass. All six focused
CTests pass.

The next placement comparison should start before the incoming
L2 contact takes load. Use the support demand for the next
handoff when selecting its touchdown point. During load transfer,
treat the touching position as provisional until the toe
settles under load and measured plus issued reach can cover
the planned flight and landing. If the triple has no viable
placement, keep the remaining outgoing feet planted and try a
single fitted repositioning step with the verified support set.
Keep ownership through the resulting loaded landing or through
a measured, supported cancellation. This addresses the observed
loss of reach during load transfer and preserves a way to move
when a simultaneous tripod cannot fit.

The controller variants remain test-local. Build sources,
compressed traces and continuation-metrics.json are under
/mnt/d/hexapod-wsl-recovery/support-coordinator-YT3bMj/response-reservation/owned-body-continuation.

### Check the preceding receiver touchdown

On the earlier-booking replay, L2's preceding scheduled swing
runs from 57.280 to 57.470 s. Its first Cartesian request
is already at 59% swing phase, about 121 mm horizontally from
the measured toe. L2 reaches only 0.15 mm of middle-swing
clearance. The measured foot has yet to follow the trajectory
when the receiver is booked. The 15.8 mm of motion during load
acceptance is downstream of this missed placement, rather than
a clean touchdown moving away from a known foothold.

A test-local comparison intercepts that late release and books
the preceding R3/L2/R1 group from a planted pose. It preserves
the previous group's receiving anchors and issued preload. Two
options use the same unload and fit checks. One tries the
existing compact touchdown. The other searches up to 14 mm
around it and ranks touchdown candidates by remaining reach at
the current and projected body pose, before fitting from the
issued joints. The projected pose uses the body rates captured
at booking, over the existing load and landing interval.

The three-foot reservation starts at 57.280 s and reaches two
ready samples at 57.445 s. At the first flight fit, L1 gives
the receiving triangle zero forecast support. Both options
cancel before lift. The touchdown selector runs only after the
support and landing budget leaves time for flight. The two
target replays have the same physics digest
c7a71e5cad49ccd963696c5f5949bfc58de833b44d0f508ff4d74b557d590ae4,
so this comparison exercises ownership and leaves the placement
selector unexercised. The earlier group alone scores 285/299 on
the target. The comparison with selection enabled scores
294/296 and misses one progress gate.

The single-foot comparison keeps the other feet planted and finds
a receiving triangle from all observed loaded feet except the
donor. It ranks feasible donors by measured upcoming reach.
On the target that selects R3, with L3/R2/R1 supporting it.
The shifted touchdown is 14 mm from the compact baseline. R3
clears 8.92 mm, supplies the two-sample clearance proof and
returns to loaded contact at 57.680 s. The booked R1 support
is missing on nine samples, including one 40 ms streak. Other
feet remain available, but the test does not qualify a backup
triangle for that interval. The target finishes 287/300 and the
control 288/294, with a 63.63% progress interval in the control.
L2 still has a later clearance miss.

To isolate L2 specifically, two runs constrain the experimental
donor to that foot while retaining the same receiver selection,
unload proof, reach, and fit checks. This is a diagnostic choice
for the named case. Both runs launch at 57.295 s with a 580 ms
forecast on R3/L3/R1. The compact placement reaches only 0.19 mm
of clearance. Shifting the touchdown 14 mm improves the forecast
reach margin and brings physical clearance to 0.83 mm. Neither
supplies the 2 mm flight proof. Both runs subsequently stop at the
velocity-domain gate and score 270/282. There are no held physics
samples. A good geometric landing point and a fitted command
still require the mechanism to leave the ground.

On the comparison route, the three-foot selector does execute
three 14 mm changes and the existing endpoint proofs pass on
all three returns. That run collects only 58.83% during the
following TRIPOD interval. The motion and support continuity
need qualification alongside any landing objective.

The exact attribution replay with servo capacity traces keeps
the shifted L2 physics digest. At 57.485 s the final joint
target's body-frame FK is 23.1 mm above the measured foot.
The post-IK rate limiter contributes zero vertical error on
that sample. Femur and tibia position errors are 0.325 and
0.272 rad. The body has dropped 2.4 mm from launch, and L2
is carrying about 0.01 N. Across 77 aligned capacity samples,
none saturates. Peak applied torque is 7.0%, 7.8%, and 4.0%
of available torque at coxa, femur, and tibia. This localizes
the missing ascent to joint tracking with the body supported
and the foot almost unloaded. A farther change to nominal
touchdown alone cannot address the observed tracking gap.

For the next controlled comparison, use the same measured
single-donor booking and compare L2's actual response to bounded
ascent paths before varying the touchdown. Choose and verify an
apex from the issued joint pose, hold translation until raw
clearance, and retain the other five feet's stance while the
foot lifts. Keep the safe support deadline and loaded-land
proof for the complete maneuver. Compare against the successful
R3 step to identify what the L2 plant needs for the same
world-clearance response. A successful candidate must recover
the main route and the comparison progress gate.

The variants remain test-local. All six focused CTests pass.
Sources, traces, and preceding-placement-metrics.json are under
/mnt/d/hexapod-wsl-recovery/support-coordinator-YT3bMj/response-reservation/owned-body-continuation.

### Compare L2 ascent paths under the single-foot reservation

The new test-local comparisons keep the 14 mm touchdown choice
and the same L2 unload and receiving proof. The ascent starts
from the final issued joints and aims at a waypoint referenced
to the measured toe. The measured-clearance hold uses the
existing executor and the spare time after fitting the ascent
and descent. If the toe never clears, the last feasible descent
can still make the bounded return. No contact confirmation or
landing threshold changes.

The control with the new ascent screen disabled reproduces
aa06565f0f1dd8d642445622eddce4f3b520e28671f426d8753bf551c87e0cf7
and reaches 0.83 mm. The vertical waypoint asks for a 24 mm rise
above the measured toe. It fits an ascent of 159 ms with a
99 ms measured-clearance wait budget. The foot peaks at 0.21 mm.
An unconstrained inward waypoint search picks zero lateral
motion and produces the same physics digest as the vertical
test. That replay is a duplicate, so the distinct inward trial
requires a nonzero retraction.

The instrumented R3 reference retains its original physics
digest and confirms the 8.92 mm lift and loaded landing. At
190 ms after launch, both R3 and baseline L2 have a requested
world toe height near 42 mm and body drops near 2.5 mm.
R3's remaining body-frame tracking gap is 15.1 mm and its
raw clearance is 8.85 mm. L2 has a 23.1 mm tracking gap and
is still at the plane. The successful step has little tibia
angle error once it starts rising. This motivates a lift
waypoint led by one pitch joint, keeping the other pitch joint
near its measured position at the apex, and retaining the
ordinary joint-rate fit from issued state through landing.

Requiring an inward component selects 6 mm of retraction. The
flight fit stays within the same support horizon and predicts
a 185 ms ascent. Actual clearance peaks at 1.18 mm. The route
completes at 284/297 with 79.39% progress in the final TRIPOD
interval, and the named flight remains unverified. The result
improves both clearance and scenario completion compared with
the 0.83 mm baseline and its later velocity-domain stop.

The one-pitch-joint search requires the IK round trip, the same
reachable swing and landing, and nominal ascent waypoints of
24, 18 or 12 mm. It finds no feasible path in that set before
the reservation expires. The test cancels while still planted
and later stops at the velocity-domain gate. This is a result
about the searched waypoints and time window. It leaves the
measured response to a short single-joint command unresolved.

The other test preserves the issued normal preload on the
two standby feet. Their captured depths are 7.4 and 14 mm.
L2 peaks at 0.15 mm and the booked triangle has a 160 ms
continuity gap, with R3 missing on 54 of the 55 deficient
samples. Holding the two standby feet at
their prior depths changes the load distribution even when
their horizontal targets are held. This is not a viable
continuity improvement in the target replay.

On the comparison route the inward fit completes a verified
2.84 mm lift and loaded return on L3. Overall clearance
scores 291/294 and progress in the first resumed TRIPOD
interval is 65.07%, below 70%. The inward trajectory remains
an experimental lever, with a clearance miss on L2 and a
progress miss on the comparison.

Combining the inward path with the standby preload gives
0.36 mm clearance and a 180 ms booked-triangle continuity gap.
It completes at 283/297. The isolated inward path has only
three missing receiving samples, with no consecutive gap
longer than 5 ms. Preserve this distinction when comparing
lift and support policies.

The likely next useful experiment is a short, rate-limited
joint-response probe from the captured L2 pose, with five-foot
support ownership and the same stop condition. It should measure
femur and tibia responses separately before designing a flight:
the full-height one-axis fit could not launch, and successive
whole-swing waypoints tend to change both joint errors and
contact geometry. Compare the measured response with the same
probe on R3, and use any improvement to shape the ascent ahead
of the loaded landing. Keep the usual 2 mm clearance proof
for the resulting complete flight.

All variants are test-local. The six focused CTests pass.
Raw traces, test sources and ascent-comparison.json are under
/mnt/d/hexapod-wsl-recovery/support-coordinator-YT3bMj/response-reservation/owned-body-continuation.

### Isolate the femur and tibia response at the captured pose

The single-foot simulation reservation repeats the L2 and R3
bookings from the diagonal replay. At the same unload proof
for each subject, a single pitch joint receives a 0.10 rad
pulse in the direction that raises measured FK. The other two
joints keep their last issued angles. The pulse ramps over
80 ms, holds for 80 ms, and returns over 80 ms. A further
80 ms is reserved to settle inside the existing fit and
landing deadline. The joint-rate fit and FK-to-IK round trip
check the pulse before it can run. The final runtime slew
and state guards still apply.

The five other feet stay under the same support coordinator.
If two consecutive samples have no valid measured receiving
triangle among those feet, the experiment returns toward the
original command. This uses raw contact and load plus the
existing hull check. The command is also compared with a
sham that holds the pre-pulse issued angles at the same
booking. Each within-leg comparison checks a digest of
the complete physics prefix through the first pulse sample.
The R3 and L2 captures have different joint poses and support
states, so their cross-leg response is a comparison of the
two handoff states. It does not identify a hardware difference
between the motors.

The audit checks actual emitted angles for isolation, separates
toe movement from chassis height change, and records torque
use and receiving load. If either run loses support, the
paired assessment ends before that sample. Full-flight
qualification is separate from the pulse response.

Both initial L2 pulses reach the full 0.10 rad emitted
command and hold the other joint commands to trace precision.
After 160 ms, the matched sham gives the following changes:

| L2 pulse | Femur response | Tibia response | Peak raw toe rise relative to sham |
| --- | ---: | ---: | ---: |
| Femur −0.10 rad | −0.050 rad | +0.060 rad | 0.187 mm |
| Tibia −0.10 rad | +0.017 rad | −0.026 rad | 0.107 mm |

The femur pulse changes the tibia angle more than it changes
the commanded femur angle. At the end of the hold the femur
pulse has raised the toe only 0.035 mm relative to the sham,
with 1.17 N of measured normal load. The tibia pulse ends
0.078 mm lower than the sham, with 1.58 N of normal load.
Neither pulse supplies meaningful ground clearance. Both
test the load transfer under held command, with appreciable
normal load returning during the hold. They do not measure
free-joint response.

The R3 sham loses its support proof at 75 ms, while the
active pulses retain it. For a fair comparison the shared
supported window stops at 70 ms, just before full amplitude.
At that point the R3 femur pulse has changed the femur and
tibia by +0.007 and −0.013 rad, with 0.060 mm more clearance
than the sham. The R3 tibia pulse changes the tibia by
+0.019 rad and the femur by under 0.001 rad, with 0.177 mm
more clearance. Neither early R3 comparison covers a full
supported hold.

The late L2 comparison keeps the ordinary approach until the
fitted apex has had one actuator response interval and raw
contact and normal impulse have both been absent for two
consecutive samples. The move begins at 57.515 s with 0.30 mm
clearance and zero load. The shorter pulse uses a 45 ms ramp
and a 40 ms hold to fit the remaining reservation. All three
captures share an exact physics prefix through that sample.
Neither active pulse nor the sham touches during the measured
85 ms ascend-and-hold window.

| Late L2 pulse | Femur response at hold end | Tibia response at hold end | Toe rise relative to sham at hold end | Peak physical clearance |
| --- | ---: | ---: | ---: | ---: |
| Femur −0.10 rad | −0.042 rad | +0.012 rad | 4.10 mm | 6.67 mm |
| Tibia −0.10 rad | +0.003 rad | −0.041 rad | 1.84 mm | 2.81 mm |

Both late pulses satisfy the raw clearance proof. The femur
pulse produces the larger vertical response and reduces the
uncommanded tibia displacement substantially relative to the
earlier grounded pulse. The chassis height difference from
the corresponding sham is less than 0.06 mm at either hold
end. The active axes remain well inside the torque envelope.
The early and late pulses use different postures and times,
so this comparison supports choosing the command phase by
observed unloading. It does not isolate contact removal as
the sole explanation for the response difference.

Neither diagnostic probe achieves a loaded landing. Its return
is intentionally to the issued angles at pulse entry, which
are already near the apex. The original loaded-landing
observer times out. A candidate that keeps the late femur
boost needs a separate rate-feasible descent inside the
original support deadline.

### Return from the late femur boost to the planned foothold

The follow-up retains the late femur pulse and fits a new
descent to the original landing joints. The physics prefix
through pulse entry matches the diagnostic. At that sample,
240 ms remains to the original reservation deadline.
The rate-feasible descent needs 108.4 ms after the 85 ms
ramp and hold. Ground tracking blends in over that descent.
The observer still requires two clear samples followed by
two loaded samples, and the controller accepts landing load
only after the fitted arrival time.

The target has 6.81 mm peak raw clearance and confirms flight
at 57.575 s. It confirms the loaded landing at 57.710 s,
with 2.33 N at the end. The qualifier verifies the L2 return.
The booked triangle has six missing samples, each isolated
to a single control period. The full route completes at
285/297 with 79.59% final TRIPOD progress, all progress gates
passing and no held states. Other WAVE exchanges and ordinary
clearance misses remain open.

This run is a named L2 result with diagnostic selection.
The practical follow-up is to reserve a late ascent and
descent only for a supported, previously unconfirmed flight
that is already unloaded, then evaluate automatic donor
selection on the independent comparison and nearby cases.
The next gate is preservation of the receiving triangle
through flight, including explicit qualification of any
backup that substitutes for a missing receiver.

The variants and response summaries are under
/mnt/d/hexapod-wsl-recovery/support-coordinator-YT3bMj/response-reservation/owned-body-continuation.
The six focused CTests pass.

### Automatic donor and backup support for late recovery

Start from the exact named L2 recovery and observe the
receiving contacts during the fitted flight. For each sample,
the test-local support trace enumerates the other feet with
raw manifold contact and more than 1 N of load. It checks
the support hull and reach for each possible triangle through
the next control sample. A backup is paired only if the same
triangle is viable on adjacent samples. The trace alone does
not transfer ownership. The offline audit checks its loaded
mask against the physics trace.

The first automatic ranking previews the tripod that will
need to carry load at the following handoff. For each departing
foot, it compares the worst reach of that future tripod over
the projected body path if only that foot can reposition.
The shift is bounded by the existing 14 mm placement search.
Current support and flight permission remain separate. The
observer reports its choice while leaving ordinary selection
and actuation in charge. A late recovery also needs an
unconfirmed ascent, two unloaded samples, and a fitted return
within the current reservation. Previously confirmed flight
disables the experiment on that step.


The observed ranking at 57.280 s prefers L2 over R3.
The following tripod's predicted minimum reach reserve is
−14.39 mm with L2 and −27.41 mm with R3. Both forecasts are
negative. The score prioritizes the search, and the current
receiving forecast still controls whether a step can launch.

| Replay | Observation-only control | Automatic selection and recovery |
| --- | --- | --- |
| Target | 287/300 clearances, R3 selected | 285/297 clearances, L2 selected. Exact named L2 physics digest, verified 6.81 mm clearance and loaded return. |
| Passing comparison | 294/294, all gates pass | 294/294, same physics digest and no fitted recovery. |
| Transition 5 ms early | 296/300, route completes with unresolved step and landing gates | Exact observation-only physics digest. No fitted recovery. |
| Transition 5 ms late | 263/266 before native fusion reports a timing failure at 54.145 s | Exact observation-only physics digest and same early stop. No fitted recovery. |

The target confirms that the automatic code can reproduce the
successful named L2 step. The overall route still misses WAVE
exchange and clearance gates. The modified schedules did not
exercise this step, so neither qualifies the timing tolerance
of the recovery. All four automatic runs have zero held states.
The comparison and both timing controls rule out actuation
changes where the experiment does not trigger.

The L2 flight audit cross-checks 86 support samples against
the raw physics trace. The primary R3/L3/R1 triangle has six
one-sample endpoint/load gaps. The only alternative paired
triangle, L3/R2/R1, passes on four samples elsewhere and on
none of the six gaps. No alternative triangle qualifies even
for a single sample at a primary gap. A pair at departure
does not establish a backup over the reserved flight.

Three gaps retain more than 1 N of average normal load on the
missing endpoint receiver. The other three have a receiver
below the 1 N floor, including one sample where the endpoint
flag also drops. R3 ranges from 0.618 to 1.439 N across its
five gaps. R1 reports 3.049 N during its endpoint gap. The
affected feet stay within 0.043 mm of the plane at all six
samples, and load and endpoint evidence return on the next
sample. The load is accumulated over the 5 ms interval.
It cannot prove load at the endpoint or continuous support
through every physics substep. The existing interval rule
requires the same 1 N floor, so it cannot fill all six gaps.

Four gaps occur before the fitted late boost, and the
primary receivers already miss a sample during booking.
The landing correction therefore cannot resolve this support
condition by itself. Keep selection and recovery test-local.
The next intervention should qualify a receiving plan before
lift by changing the body path or receiver placement, with
explicit load and reach evidence for a different triangle when
the primary is absent. Recheck the L2 clearance and loaded
return on the resulting trajectory. Preserve the original
load, geometry and landing gates.

The six focused CTests pass. The logs, matching digests,
recovery-results.json, and per-gap support-gap-detail.json
are under
/mnt/d/hexapod-wsl-recovery/support-coordinator-YT3bMj/response-reservation/owned-body-continuation/automatic-late-recovery.


An instrumented replay with the same physics digest identifies
the geometric limits. The primary triangle is endpoint-loaded
on 80 of the 86 samples, and passes the geometric forecast
on 43. R1 fails the reach inset on the remaining 37 loaded
samples. At the six endpoint/load gaps:

| Time | Result for all endpoint-loaded alternatives |
| --- | --- |
| 57.365 s, 57.385 s | Only two loaded receivers. |
| 57.425 s, 57.505 s | The sole loaded triangle fails L1's reach inset. |
| 57.530 s | All four loaded triangles fail R1 or L1 reach. |
| 57.600 s | Three loaded triangles fail L1 reach. The fourth fails hull margin. |

Every rejected alternate at a gap has zero completed forecast
horizon. This includes a failure at the measured pose or at
the next 5 ms sample. The R1 reach losses occur even on
samples with endpoint contact and sufficient interval load.
Both have to be accounted for before relying on the primary.
The per-triangle limit trace is in support-limit-detail.json
under the sibling automatic-support-reach directory.


A second replay keeps the same digest and tests counterfactual
body translations on a 2 mm planar grid within a 6 mm radius.
The shadow check preserves the measured anchors, measured
load mask, orientation and rates, and evaluates the same
5 ms support forecast for both primary and alternate
triangles. The same shift of −2 mm in world X permits the
geometry of L3/R2/L1 at 57.530 s and 57.600 s while keeping
primary geometry valid. No tested offset produces any
alternate for the first four gaps. Two of those need more
loaded contacts and the other two still fail geometry.

The offsets carry no physical load prediction. A small
body correction by itself has no evidence of closing all
six gaps. Test the upstream receiving plan with time to
seat and verify a fourth receiver before departure. Qualify
the primary and an alternate across the planned body path
using the existing reach and margin gates. Then verify
the receiver loads on the actual motion and confirm that
the L2 flight and return still pass. If no overlap is
feasible while the toe remains planted, use the preceding
foothold to change the receiver geometry before committing
the flight. The geometry sweep is recorded in
support-overlap-detail.json under automatic-support-overlap.


### Prepare a fourth receiver before lifting L2

The test-local planner considers both remaining planted feet
as a fourth receiver. It selects a primary and an alternate
that share a reachable, stable body path. The primary stays
as booked. Candidate forecasts use measured anchors, the
existing braking model, and planar shifts within 6 mm.
The launch check uses the full fitted swing and landing
duration with the measured pose. Both triangles need two
fresh geometry and load observations before donor release.

The shadow replay preserves the automatic L2 physics digest.
At booking, it selects R2 and the L3/R2/R1 alternate, with a
6 mm shift toward negative world X. It predicts 580 ms of
overlapping support at booking. The observed, unmodified
route already has two paired samples at liftoff and a
460 ms overlapping forecast for the 460 ms flight window.
R2 starts at 2.47 N with 7.41 mm of issued depth. As the
parked foot target takes over, the issued depth decays and R2
repeatedly drops below the 1 N floor. A stronger booking
forecast alone would have approved the same departure.

Two preparations wait for the existing 80 ms transfer time.
The first applies the planned body correction. The second
also adds up to 2 mm of measured-load-guided normal depth
for R2 before release. Neither sees two paired samples after
the transfer time, and both keep L2 planted through the
250 ms preparation deadline. In the height-adjusted run
R2's standstill load oscillates between 0 and 1.30 N after
the initial 80 ms. Both runs complete the route with no held
physics samples and an unverified L2 return.

A matched follow-up starts from the selected standby's last
issued depth, commands the original planar anchors, and
adjusts that one normal target using measured load. It
requires the two fresh samples without adding a fixed
preparation dwell. L2 launches 45 ms later than the shadow
and achieves 5.85 mm of clearance and a verified loaded
return. R2 carries above 1 N with endpoint contact on
19 of 77 flight samples. The six primary gaps still
have no paired backup.

This follow-up exposed an ownership conflict in the trial.
The preparation writes a standby target about 6–8 mm below
its captured anchor. During flight the inactive-departure
branch replaces that target with the parked anchor. The
issued depth is only 0.16–0.62 mm at the six gaps. The
follow-up therefore measures the preparation and launch
checks, with the proposed standby depth lost during flight.


In the matched replay that preserves the target through
flight, the launch stays at the same sample. R2 meets the
endpoint and load proof on 90 of 92 flight samples. Five
of ten primary gaps have a viable paired backup. At 57.550 s
L3 loses its endpoint flag while reporting 4.42 N over the
bus interval. At 57.555 s L3 carries 8.21 N, but both R3
and R2 drop below 1 N and there is no qualifying triangle.
The existing two-sample support stop interrupts ascent
30 ms into the fitted femur pulse. L2 peaks at 1.90 mm
and times out without a verified return. The continuing
load target substantially improves R2 support, while the
route still fails support continuity and physical clearance.
The unaffected comparison retains its exact 294/294 replay
and all gates. No run in this batch reports a held state.

The raw trace at the stop distinguishes an endpoint
gap from the next sample's load redistribution. Retain
the stop and its existing load floor. The next comparison
splits load across the four feet using the primary and
alternate static solutions and tests whether the combined
references sustain observed support while L2 is in flight.


The coordinated load trial blends the two static triangle
solutions to maximize the smallest predicted receiver load.
It uses the same preparation, launch and original swing fit as
the preserved-target trial. After liftoff it adjusts R2's normal request
and makes bounded, filtered corrections to the three primary
targets. The shadow version observes the same load calculation
and reproduces the exact preserved-target physics digest.

With the shared load commands, R2 has endpoint contact and
more than 1 N on all 77 flight samples. The paired backup
covers seven of twelve primary gaps. The current two-sample
support guard lets the fitted ascent continue. L2 clears
5.78 mm and verifies a loaded return at 57.725 s at 1.47 N.
Five gaps still lack a viable alternate, with R3 below the
endpoint/load test. The route stops later at 58.580 s with
invalid completed fusion height and velocity near 0.25 m/s.
It has 271/282 clearances and zero held physics samples.
The full-route and continuous-support gates remain red.

At the observed four-foot total load, the best static blend
puts at least one receiver at or below 1 N on 70 of 77
flight samples. Its predicted floor spans 0.73–1.04 N and
is below 1 N at all five uncovered gaps. This calculation
uses the planned pair of triangles and shares for the
projected chassis position. It is a capacity screen for
that support geometry and observed load, with no claim of
a bound on every dynamic load distribution. Maintaining
R2 alone can shift a weakness onto R3.

Keep the test-local setup. The next receiver placement
comparison should rank candidate body paths and prior
footholds by load headroom as well as reach and hull margin.
It should retain the existing 1 N evidence requirement and
the support stop. Require observed loaded support throughout
the fitted ascent and return, then verify the route through
the ensuing body-motion handback. Ground force forecasts
carry no release authority before those observations.

The focused swing, support and foothold CTests pass. The
experiment sources and fourth-receiver-results.json reports
are under the sibling prepared-fourth-receiver,
retain-fourth-receiver, retain-fourth-through-flight and
four-receiver-load-share directories in the continuation
workspace.


A planar screen ranks fixed offsets using the 77 archived
flight samples, raw sphere centres and measured total load.
It uses the base hull margins and chassis projection. A
6 mm body offset raises its predicted load floor above 1 N
on 32 samples. Pairing that with a fourth-receiver placement
raises the count to 44. The strongest screened foothold is
L3, a primary receiver shared by both triangles. Moving
L3 14 mm toward negative sim X and the body 6 mm toward
positive sim X brings 76 of 77 samples above the floor.
The worst sample remains at 0.88 N. R1 placement reaches
74 samples. This screen omits joint reach, tilt and dynamic
tracking. Use L3 as the first preceding-foothold candidate
for the full forecast, with R1 as a comparison. The sweep
and frame assumptions are in planar-load-screen.json.

The independent comparison on the final shared-load binary
reproduces all gates and the exact 294/294 physics digest.


### Precede the L2 flight with a load-aware L3 foothold

The named replay has an existing fitted L3 swing in the
preceding R2/L3/L1 group at 56.500 s. Use that swing to test
the placement hypothesis. The diagnostic selects that
reservation only. The proposed 14 mm negative server-Y
touchdown passes IK, the reach inset and the existing joint
rate fit. The shadow route retains the original physics
digest, clearance, landing and subsequent fusion stop.

The full host-frame shadow check uses measured FK anchors,
the tilt-dependent hull margin, the reach inset, joint IK and
a 5 ms forecast. It evaluates the same 77 samples as the
shared-load trial.

| Fixed offset | Both triangles pass geometry | Static load floor above 1 N | Both conditions |
| --- | --- | --- | --- |
| None | 37/77 | 7/77 | 6/77 |
| L3 alone, 14 mm | 37/77 | 76/77 | 37/77 |
| Body alone, 6 mm | 33/77 | 76/77 | 33/77 |
| L3 and body | 33/77 | 77/77 | 33/77 |

The same R1 reach-inset limit rejects both triangles on
40 samples before the body shift and 44 with it. The L3
offset improves the force geometry without recovering
R1's reach. The force screen alone misses that constraint.

Physical-simulation comparisons retain the existing load
and deadline tests. The full 14 mm L3 command changes the
measured L3 sphere position at loaded contact by 4.17 mm
toward negative sim X. L3 verifies 10.12 mm clearance and
a loaded landing. L1 returns with only 0.17 N and the group
fails. The later L2 trial is skipped, so the foot-only and
combined modes have identical physics digests and the
combined body shift is unexercised. The body-only run
reaches L2, gives it 0.49 mm clearance and loses the
primary receiver for up to 75 ms. The 6 mm body correction
at L2 reservation is not a viable independent fix.

The 7 mm command changes L3's measured placement by 1.84 mm
at its loaded landing. The three preceding landings verify,
including L1 at 1.37 N. The one-shot handback evaluates the
tripod at 56.985 s, when L1 carries 0.24 N. It discards the
receiving group and never books the named L2 swing, even
though the raw triangle has two loaded samples by 57.110 s
and several pairs around the original L2 booking. Test
retaining a candidate through the existing follow-on
window, with the same fresh two-sample release check.
A separate descent-only fit preserves L3's original
ascent, descent start and arrival to isolate the landing
placement from the other outgoing feet's lift.

An additional exact shadow screen varies R1's prior foothold
with L3's full offset. It keeps both hull and reach tests and
all 77 measured load samples. The best R1 shift is +5.36 mm
server X and −12.93 mm server Y. With no body shift, the
pair passes both geometric and static load screens in all
77 frames, with a worst predicted load of 1.012 N. Adding
the 6 mm body shift increases that prediction to 1.162 N.
The simulation has only evaluated these R1 offsets as
geometry. A practical route needs a preceding R1 landing
that realizes the offset, a verified group handoff, and
observed loads before signing off the later L2 flight.

The six focused swing, support and foothold CTests pass.
The source and result logs are in preceding-l3-load-headroom,
paired-receiver-load-headroom and l3-landing-handback
under the continuation workspace.


Retaining the completed 7 mm group as a candidate lets
the existing two-sample check book L2 at 57.205 s. The
following readiness is still separate from the preceding
group's receipt of load. R2 is endpoint-loaded on 50 of
51 preparation samples, and both triangles qualify together
on 21. At only three samples is L2 also below 1 N. None is
consecutive, so the 250 ms preparation expires without
departure. Candidate retention therefore addresses the
one-shot handback failure and exposes donor unloading as a
distinct blocker.

The descent-only refit tests the original 85.38 ms L3
descent window. The 14 mm target cannot meet the old
descent start and arrival under the same joint-rate limits.
The probe executes the original trajectory and reproduces
the shared-load digest. It does not qualify a modified
descent. The full-swing fit passed because it could move the
apex and change its available descent timing.


Separating planted unloading from liftoff produces the
expected two-sample windows. The three original receivers
authorize bounded preparation while the donor is planted.
Both triangles still need fresh load and geometry proof
for release. L2 spends 36 of 51 preparation samples below
1 N, compared with 21 when backup proof also gates
preparation. At 57.325 s and 57.360 s the controller reaches
two consecutive preflight load samples. At both opportunities,
the fitted swing is rejected because the R1 reach inset
gives the stored primary anchors zero forecast duration.
The readiness fix moves the bottleneck to measured reach
and does not relax any launch gate. The route completes
at 282/296 clearances with zero held states. Its passing
comparison keeps all gates and the exact 294/294 digest.
Results are in l3-unload-before-release.


The fresh-anchor instrumentation repeats the same target
physics digest and compares both geometric forecasts at
the two preflight opportunities. Refreshing the observed
anchors buys 20 ms for both triangles at 57.325 s and
zero at 57.360 s. R1's reach inset limits both, and the
largest difference between stored and observed world toes
is 0.62 and 0.99 mm. Raw sphere motion from booking
is consistent with that small difference. A fresh-anchor
update cannot supply the required swing and landing
duration on this trajectory. The next physical-simulation
test should plan R1's earlier touchdown jointly with L3,
retain the successful staging checks, and verify the
measured placements through the actual L2 flight.
The matched replay and traces are in l3-fresh-reach-horizon.


### Place R1 before the load-aware L3 handoff

The last scheduled R1 exchange in the named replay commits
at 55.155 s and misses lift. Its peak raw clearance is
0.076 mm. The later R1 opportunity is a separate loss of
load during commanded TRIPOD stance. The raw foot is
unloaded and at least 2 mm clear from 56.135 s, reaches
26.63 mm at 56.265 s and returns to loaded contact at
56.365 s. The ordinary stance controller still owns that
leg throughout the interval.

The named diagnostic observes that interval without lifting
a loaded foot. It captures ground before unload, waits for
two fresh airborne samples and evaluates pairs of raw loaded
observations for the other feet. The rate-feasible descent
must fit with the existing 80 ms landing window, stay
within the measured support forecast, and finish before
L3's booked departure. The comparison target is the host
FK position at the second loaded baseline sample. The paired
target adds the R1 offset from the previous screen. The
observer reproduces the earlier L3-unload physics digest.

| R1 correction | Qualifying windows | Best estimated time reserve |
| --- | --- | --- |
| 0 mm | 5 | +10.0 ms |
| 3.5 mm | 0 | 0.0 ms at rounded precision |
| 7 mm | 0 | −10.0 ms |
| 10.5 mm | 0 | −19.2 ms |
| 14 mm | 0 | −29.9 ms |

The full correction reaches the IK check. The rate and
landing window cannot fit the fixed booking clock. At the
best full-offset sample the body and support forecast both
reach the old deadline. A wider scheduling window is a
better lever to test than changing joint slew or requiring
less landing evidence.

The neutral replant actually starts at 56.270 s and reaches
verified loaded contact at 56.390 s, with 3.24 N. Its
changed contact history then leaves L1 with 0.62 mm of
clearance during the preceding L3 group. The L2 recovery
does not run. The control confirms that a valid recovered
R1 placement alone cannot qualify the subsequent exchange.

The target logs for these screens and the neutral replant
are under paired-r1-replant-ground and
paired-r1-bounded-placement in the continuation workspace.
The six focused CTests pass.


Staging the R1 landing ahead of the L3 request leaves the
original L3 preparation deadline in place. It also reserves
the existing load-transfer interval and two fresh samples
inside that deadline. This gives the unweighted R1 foot
16 feasible and forecast-supported opportunities for the
full correction. The observational replay retains the
original digest.

The staged test places R1 and verifies the loaded landing
at 56.405 s at 1.26 N. At that confirmation the raw sphere
has shifted 6.57 mm toward negative server Y relative to the
baseline loaded touchdown. The contact returns to ordinary
stance after the proof. At the nominal L3 departure at
56.430 s R1 has no endpoint contact and 0 N, even though
it reported 2.84 N at 56.410 s. The all-planted booking
condition fails. The later L3 and L2 measured flights are
unexercised, despite the route completing at 291/303 with
zero held samples. Its independent comparison retains the
exact passing 294/294 digest.

The follow-up holds the measured R1 landing anchor between
the verified touchdown and L3's booking. It starts at the
last issued normal depth, with bounded feedback if the foot
loses load. The L3 request can wait inside its original
preparation deadline. It must see the receiving tripod on
two fresh loaded samples and all feet in raw contact before
the existing group planner can book its flight. The trial
does not lower the load, geometry, clearance or landing gates.


The landing-anchor follow-up keeps the corrected R1 foot
under the measured stance owner until the L3 group takes
over. It sees two fresh loaded samples and rebooks L3 at
56.440 s, 10 ms after the original booking, within the
original deadline. At rebooking R1 reports 3.08 N with
endpoint contact. The L3 offset fits in the rebooked group.
L3 clears 10.56 mm and returns with 1.74 N. R2 also
returns loaded. L1 peaks at 1.09 mm and ends with 0.19 N,
so the three-foot group fails and the L2 test is still
unexercised. The primary triangle has 17 missing samples
during the group, 13 involving R1. The new handoff proves
receipt and transfer of ownership, with support continuity
through the entire group still open.

The target completes at 289/300 with zero held samples.
The independent comparison retains its exact 294/294
digest and passes all gates. Results are in
paired-r1-landing-ownership. L1 has 33 samples with zero
normal impulse, no endpoint and the original receiving
triangle loaded. A bounded ascent and descent can therefore
be screened at L1's own unloaded window while retaining
the existing support stop, landing deadline and clearance
criterion.


The L1 late-ascent screen finds 17 supported unloaded
windows. The diagnostic fitter originally admitted only
a single-donor experiment. Allowing the named L1 group
trial through that scope check produces a femur pulse with
a 97.0 ms fitted return. The observer reproduces the
landing-anchor run exactly. On the active run the existing
support stop fires 50 ms into the pulse. L1 still clears
5.87 mm and returns at 56.950 s at 1.23 N. L3 and R2
also verify their returns. The target completes 292/303
clearances and clears the prior measured-TRIPOD-return
failure. Sixteen group-support gaps remain. The independent
comparison retains the exact 294/294 digest and all gates.

The next L2 departure request waits at 57.125 s with one
valid receiving sample. At 57.130 s the receiving tripod
has its second loaded sample. Two outgoing feet still
lack endpoint contact, so the all-planted booking gate
cannot pass. The current branch discards the request at
that point. At 57.135 s the baseline trace has all six
endpoints. A targeted follow-up retains the named request
through its original expiry and requires both the existing
loaded-receiver proof and all-planted check before booking.
The earlier placement and L1 results are in
paired-r1-l3-l1-fitted-recovery.


The retained L2 request initially sees one loaded receiver
sample, then two samples without all endpoints. It stays
available through several failed geometry and contact checks.
The next eligible reservation selects L2 at 57.165 s.
The receiving forecast and the common primary/alternate
forecast allow the fitted 460 ms window. L2 launches at
57.175 s and the late recovery reaches 5.16 mm of
physical clearance. It verifies the loaded return at
57.630 s at 1.29 N. This run exercises both planned
footholds and the downstream L2 step.

The later flight has 13 primary support gaps, three with
confirmed backup support. R2 supplies endpoint and more than
1 N of load on 90 of the 91 audited samples. The 10
uncovered gaps leave support continuity open. The route
completes all 12,700 samples, with 283/298 clearances,
all command-progress gates passing and no held states.
The independent comparison preserves the exact 294/294
digest and passes all gates. The sequence stays test-local.
The scorecard and raw support audit are in
paired-r1-l3-l2-pending-book.


### Resolve the paired L2 flight support gaps

Replaying the final paired route with compact physics-substep
and controller-geometry traces preserves its exact digest.
The three outer substeps per 5 ms response sum to the bus
impulse for each foot. The last substep manifold mask matches
the reported endpoint mask. No traced substep is held.

Eight of ten uncovered gaps retain more than 1 N of mean
normal load on every booked receiver over the bus interval.
Each still has at least one booked foot with zero normal
impulse in an outer substep. R3 has a whole 5 ms interval
without normal impulse at 57.405 s. At 57.420 s its impulse
is concentrated in the first outer substep, giving 0.88 N
over the full interval. The gap evidence cannot establish
continuous load through all substeps.

On all 13 primary gaps, R1 fails the existing 4 mm planning
reach inset for the measured primary triangle. The stored
anchors remain joint-reachable. A backup with R1 inherits
its reach issue. The alternatives excluding R1 are limited
by L1's inset or the support hull. At 57.355 s only two
endpoint-loaded feet remain outside the donor. The small
vertical toe changes do not recover these geometric reserves.

The shadow path test holds recorded contacts and impulses
fixed. It evaluates 29 planar body offsets within 6 mm and
32 placements each for R1 and L1 within 7 mm. A 2 mm
backward body shift (negative server X) restores the primary
forecast on 89 of 91 interval-loaded samples, up from 13.
It predicts six paired endpoint backups and 11 possible
single-frame primary continuations at the 13 gaps, with
overlap accounting for 12 covered gaps. The missing 57.405 s
sample still has no viable support path under the frozen
observations. An additional 3.5 mm forward R1 foothold gives
the same 12-gap ceiling. L1 alone reaches seven, through
backups. These are geometry and recorded-evidence checks.
They do not predict how actual load redistributes.

The first live simulation trial blends the 2 mm correction
into the existing primary stance body reference over the
existing transfer time. It keeps the paired setup and all
release, support and endpoint checks. The substep census and
path results are in paired-flight-support-census and
paired-flight-support-path-screen.


The immediate body-reference correction reduces primary
gaps to three, with two confirmed backups, but the L2
recovery never fits. L2 reaches 0.15 mm of clearance and
finishes as a missed lift. At the matched 57.500 s sample
the chassis is 2.47 mm behind the original run. The
original accepted late pulse had already started by this
time. This confirms that the pose path affects the support
pattern and the donor's unload together. The variant does
not qualify despite the lower gap count. Its comparison
keeps the exact passing 294/294 digest. The run is in
paired-flight-body-reach-relief.

The earlier launch forecast also assumes the chassis
brakes from its measured booking velocity. On the original
tape the chassis instead moves 10.05 mm forward by L2's
loaded return. A forecast using the booking velocity and
the existing 80 ms time constant would move it 3.11 mm
backward. R1's measured foot moves only 1.47 mm forward
in that interval. The reference and the measured path have
different reach needs.

Two follow-ups separate geometry from the launch
conditions. The first starts the same body correction
after the L2 boost has been fitted, leaving the original
preparation and unloaded evidence intact. The second
screens an earlier elevated approach to the unchanged R1
foothold, with time to settle before descent and the same
support and landing deadline. It tests whether better
placement of R1 can recover reach without changing the
later L2 body reference.


The delayed correction preserves the shared prefix and
the same L2 recovery trigger at 57.385 s. It verifies
5.12 mm clearance and a loaded return at 57.620 s at
1.69 N. It still has 13 primary gaps, of which only two
have a confirmed backup. Five gaps precede the correction
in both runs. Of the eight later gaps, the original run
covers three and the delayed variant covers two. It adds
no demonstrated continuity benefit. The target scores
284/298 and passes every progress segment with zero held
states. The comparison stays exactly 294/294.

The immediate trial's three gaps are measured over the
shorter 76-sample attempted flight, compared with 91
samples in the original. Two of those three occur during
the first 210 ms, compared with five in that interval on
the original. It changes the early support pattern, and
the missed lift blocks any continuity qualification.

The first elevated R1 approach screen keeps the exact
original physics digest. Its 14 mm approach height provides
no fitted candidate in the staged window. The follow-up
screens smaller heights under the same minimum flight
evidence and retains the original foothold and deadline.


The lower R1 approach search checks 29 samples with
waypoint heights from 2 to 14 mm. Four samples produce a
2 mm approach fit, requiring 206–212 ms plus the 80 ms
landing window. The measured-motion receiving forecast
offers only 80–100 ms on those samples. Its braked
counterfactual offers 340–355 ms. The approach is therefore
unexercised. The observer retains the exact paired-flight
digest. Results are in paired-flight-r1-approach-search.

Keep the original paired route as the experimental
reference. The next plan should prepare and verify chassis
deceleration during the earlier R1 replant, before offering
the staged landing. Compare the measured body path with the
forecast at the fresh loaded receivers. Admit a retargeted
flight only when the measured support horizon covers its
lateral approach and descent. Then remeasure the settled R1
placement and its reach throughout L2's flight. The braked
counterfactual shows where there may be room, with live
support still required to verify the sequence.

The focused swing, support and foothold CTests pass. The
observational and active replay work stays in the test
workspace. The support continuity gate remains open.


### One owner for the measured gait handoff

The paired R1, L3 and L2 replay is now a regression fixture.
It proves one loaded L2 return and completes all progress
segments. Ten primary support gaps lack a confirmed backup.
In the same replay the braking forecast moves the chassis
3.11 mm backwards while measured chassis motion carries
it 10.05 mm forwards. The 2 mm correction experiments
show how reach, load transfer and donor clearance can move
in opposite directions. Keep these tapes and the 294/294
comparison as evidence for testing a shared handoff.

**Decision.** Make one handoff coordinator responsible for
the permitted body path, the current support ownership and
the next release. Gait phase proposes the next step. The
coordinator retains that request while fresh measurements
establish a reachable supporting stance and the existing
rate fitter finds enough time for the swing and loaded
return. The same coordinator keeps ownership through
touchdown and arbitrates a stop, reversal or recovery when
the body or support departs from the plan.

| Batch | Deliverable and exit criteria |
| --- | --- |
| H1 | Test the measured handoff lifecycle with a small deterministic state machine. A delayed request survives phase wrap and transient missing contact. Fresh consecutive evidence gates release and landing. An expired reservation, invalid or missing feedback, loss of support, or a changed command cannot authorize another departure. Verify these cases and expose the first reason that blocks progress. |
| H2 | Connect the lifecycle to one WAVE-to-TRIPOD boundary in observation mode. Reuse the existing support forecasts, swing fitter and raw proof. Compare planned braking with measured chassis motion in the earlier R1 window. Verify the passing comparison's physics digest and report the candidate decisions on the failing window. |
| H3 | Let the coordinator own that boundary in a default-off simulation trial. Begin with a conservative body path and at least the existing support margin. Keep the measured anchor and request through load transfer. Require enough measured support horizon for approach, descent and landing. If the path leaves its admissible range, keep the remaining feet planted and use a bounded return or replan. |
| H4 | Compare the paired target, the passing comparison, nearby timing changes and one stop or reversal. Check raw clearance, loaded landing, support continuity, held states and command progress together. A passing comparison where the handoff never triggers provides only noninterference evidence. Use short restored windows for iteration when their physics, controller and estimator state can be reproduced. Retain full route checks for a candidate. |

The immediate engineering target is repeatable handoffs.
Retain the gait schedules, IK, joint-rate fitter, physics
solver and existing safety thresholds. Simulator force and
joint measurements are qualification evidence. Physical
admission will need evidence appropriate to the installed
sensors and commanded-position servos. Keep that work
separate from the software prototype.

#### H1 lifecycle prototype and first H2 replay screen

H1 is implemented in the server core as
[MeasuredHandoffCoordinator](../hexapod-server/include/control/measured_handoff_coordinator.hpp).
The prototype reserves a donor and a specific supporting
triangle. Release requires two consecutive fresh samples
with the booked support, the existing donor readiness
condition, and enough measured-motion support horizon for
the fitted swing and landing grace. Expiry and command
changes cancel a pending request. Once released, loss of
support, missing evidence, a body-path excursion, or a
command change requests a return. The owner keeps the
reservation until fresh measurements confirm the donor is
loaded. The caller supplies body-path membership and return
evidence. An opt-in live caller now exists behind
`HEXAPOD_NATIVE_MEASURED_HANDOFF` (see below); defaults stay off.

The first H2 screen replays the four successful R1 approach
fits at server times 57.242–57.257 s from
paired-flight-r1-approach-search/staged-observe. The flight
plus landing grace needs 286–292 ms. Measured motion
offers only 80–100 ms, even using the best available
triangle as an optimistic bound. Braking from the measured
twist would predict 340–355 ms. The coordinator blocks all
four departures for insufficient measured support horizon.
This screen tests rejection using captured fit and forecast
values. It does not identify a triangle that can carry the
braked plan.

The archived staged-observe result has physics digest
be420b92bcd56d484b4b0cb740152e03fff79d190fad9abad66de0aa2f8e6b7f,
matching the paired target. The archived passing comparison
has digest
9d30c3aebc1ba6a810706a04c1dd8a642d99901f3951790f61bc06ede0b7078b.
The prototype was first exercised offline. The following
batch repeats both simulations with the observer enabled.

Seven focused CTests pass after rebuilding, including the
new lifecycle and archived-horizon checks and the existing
swing-rate, trajectory, foothold, contact-height, support
preview and tripod exchange tests. The next H2 step is to
feed the coordinator the actual booked triangle and fresh
simulator evidence on one boundary. Keep the braked
forecast for comparison and require achieved deceleration
and measured reach before testing a release.

#### H2 simulation observer and fixed support comparison

The observation-only R1 replay is complete. The experimental
server fed the coordinator fresh simulator samples, fixed world
anchors and the existing rate-fitted approach. The observer
did not feed decisions back into the controller. The target
and comparison reproduced all 12,700 physics samples and
both archived digests exactly. The target retained 283/298
clearances and its existing failure labels. The comparison
passed 294/294 and never entered the named R1 observation
window. Both runs had zero held states.

The observer booked L3/R2/L1 at server time 57.242 s.
Each of the four fitted approaches required 286–292 ms
including landing grace. The measured-motion reach horizon
on that triangle was 80 ms. The braking forecast for the
same triangle and anchors gave 340–355 ms. All four
departures were held for insufficient support horizon, and
the observer issued zero release or return actions.

The same replay checked all four triangles made from the
initially paired loaded feet, with anchors fixed at booking.
Load in the table means an endpoint observation. It provides
no proof of continuous force within a physics interval.

| Triangle | Loaded ticks of 10 | Measured-motion horizon on fitted ticks | Braking forecast on fitted ticks | Fits with sufficient measured horizon |
| --- | ---: | ---: | ---: | ---: |
| L3/R2/L2 | 10 | 80–100 ms | 340–355 ms | 0/4 |
| L3/R2/L1 | 7 | 80 ms | 340–355 ms | 0/4 |
| L3/L2/L1 | 7 | 0 ms | 0 ms | 0/4 |
| R2/L2/L1 | 7 | 0 ms | 0 ms | 0/4 |

L3/R2/L2 survives the three sampled L1 unloads and is a
candidate for a controlled body-path trial. Its measured
reach horizon still misses every fit. The first 15 ms of
server XY motion agree with the booking's braking estimate
within 0.015 mm. The longer raw-physics comparison from
booking through the existing loaded R1 return at 57.412 s
shows the reversal. The measured XY displacement is
(-4.05, +5.31) mm. Applying the 80 ms braking model from
the raw booking twist gives (+1.64, -3.81) mm over the
same 170 ms. The full interval includes the original R1
return, which changed the support and commands. Early
agreement does not certify the planned swing duration.

The next H3 simulation trial should begin body deceleration
while the receiving feet are still carrying load, then
reassess the full approach and landing horizon from the
achieved pose and twist. Use fixed anchors through the
reservation. Repeated load and current geometry determine
which triangle can be booked. The ten-tick L3/R2/L2 result
is a candidate for this replay. It does not justify a
hard-coded support set. Retain the existing safe return
when the horizon cannot be established. Score clearance,
loaded return and continuous support on the same run.

Both observer replays used the archived experimental server
source. At the time of that H2 observer work the regular
locomotion pipeline had no coordinator caller; an opt-in live
caller now exists behind `HEXAPOD_NATIVE_MEASURED_HANDOFF`
(see Live MeasuredHandoffCoordinator caller below). Defaults
stay off. Seven focused CTests pass. The replay builder,
scorer, raw evidence slice and run summaries are in
measured-handoff-shadow under the campaign's
response-reservation/owned-body-continuation archive.

#### H3 deceleration, anchored support and touchdown ownership

The trial booked L3/R2/L2 at 57.187 s, immediately after
the previous L1 return, with consecutive raw load evidence
on all three feet. It used fixed anchors and kept the
existing rate fitter, hull margin, reach inset, release
load and landing grace. R1 was already airborne. The
release decision in this batch admits a new return
trajectory for that leg.

Following the 80 ms braking reference raised the measured
support horizon to 140 ms at the first successful staged
approach fit, against 292 ms needed. Holding the booking
pose gave 120 ms there. Neither admitted a staged
approach. The tracked corrections reached the emitted
Cartesian targets and the issued joint FK on all 138
loaded-leg samples checked on the braking run, within
trace precision. The body motion shortfall persisted
despite those commands getting through.

Holding the support feet's vertical references at their
captured, bounded preload changed the response. In 35 ms,
planar speed dropped from 64.8 to 20.7 mm/s and the
measured horizon grew from 180 to 260 ms. The old direct
return then started and discarded the body reservation.
It lost support before landing. This isolated a second
handoff fault after the braking response.

The next test passed the shorter direct return through
the coordinator and kept the anchored stance during
flight. At 57.227 s, two consecutive samples supported
release with a 300 ms measured horizon against a 162 ms
fit plus 80 ms landing grace. At 57.417 s, the next
TRIPOD group tried to book on the same tick that the R1
executor could confirm loaded touchdown. The booked
L3/R2/L2 feet still carried load and passed geometry.
The competing reservation removed the body owner and
the return was classified interrupted.

In the retained-owner replay the scheduler held that
successor request until the existing owner finished.
R1 reached 23.74 mm of raw ground clearance during the
return. The two confirming samples at 57.412 and
57.417 s measured 1.06 and 1.10 N. All 39 endpoint
samples from release through confirmation retained the
same loaded triangle, valid geometry and body ownership.
This is sampled load evidence. It does not qualify
force continuity at the physics-substep level.

| Target variant | Clearances | R1 result |
| --- | ---: | --- |
| Archived H2 reference | 283/298 | Existing direct return landed |
| Braking reference with inherited vertical commands | 285/296 | No coordinated release |
| Booking pose hold | 290/304 | No coordinated release |
| Anchored vertical reference, original fallback | 292/303 | Fallback lost support |
| Anchored direct return, competing scheduler owner | 286/297 | Interrupted on touchdown confirmation |
| Anchored direct return, retained owner | 291/303 | Coordinated loaded landing |

All target variants above completed 12,700 physics
samples with zero held states and all command-progress
segments above 70%. Clearance totals include different
numbers of swing opportunities. The retained-owner target
still fails the downstream TRIPOD return. Its comparison
scores 294/294 and reproduces the archived digest exactly.
That comparison never exercises the R1 path. Seven
focused CTests passed. The implementation remains in
the experimental replay server.

##### Hand the pending request to the next owner

The retained-owner replay preserved R1's touchdown. Its
next group still entered the generic booking path 5 ms
later, and all three group returns went unverified.
Using the existing follow-on queue to trigger a rebook
changed no physics samples. The queue was unavailable at
this boundary. The successful rebook stores the pending
departure with the current owner before it closes, then
passes it to the existing two-sample receiver load check.

The fresh-load rebook occurs at 57.462 s and launches
the successor group at 57.542 s. R1 retains the same
1.10 N confirmed landing and all 39 previously verified
support samples. L3 and R2 now complete verified returns,
with 7.78 and 2.69 mm of clearance respectively. L1
clears 19.97 mm but times out without a loaded touchdown.
During L1's return, the R3/L2/R1 receiver triangle has
29 missing endpoint-load samples. R1 is below the
existing loaded-support criterion in 25 of those.
The longest gap is 45 ms.

The final replay scores 292/303, completes 12,700 physics
samples with zero held states, and meets every command
progress gate. Its final TRIPOD segment reaches 75.4%
of commanded progress. It retains the route's existing
WAVE misses and the unverified L1 return. Keep this as
a test-local candidate for the next handoff, with L1
touchdown and R1's loaded support through that flight
scored together. L1 already has ample clearance.

Run builders, scorecards and configuration receipts
are archived in measured-r1-deceleration under the
campaign's response-reservation/owned-body-continuation
directory. The final rebook was screened on the target.
The passing exact comparison applies to its retained-owner
predecessor.

##### Recover L1 to the measured ground after support loss

The L1 timeout reproduces with the same target physics
digest. At 57.747 and 57.752 s, R1 has no contact at the
sampled endpoint despite carrying 1.84 and 1.82 N averaged
over the preceding intervals. The existing two-sample
support guard correctly denies continuation of the nominal
motion. Its fallback blends to joint angles captured
before the lift pulse. In the later body pose those
angles leave L1 9.10 mm above the ground at expiry.

Two independent changes address different parts of the
failure on the same prefix. Keeping the previously
issued R1 depth as a floor changes no physics samples.
Adding bounded measured-load feedback on R1, using the
existing depth and rate bounds, applies at most 0.25 mm
of additional commanded depth. R1 retains endpoint
contact on both original trigger ticks. L1 continues the
nominal return and verifies loaded touchdown at 57.912 s
at 1.93 N. The receiving triangle has 15 missing loaded
samples and a longest gap of 10 ms. The original target
has 29 missing samples and a longest gap of 45 ms.

The independent ground-directed trial retains the support
trigger at 57.752 s. It fits from the last issued joints
towards the measured toe's horizontal location at the
known ground height, with the original joint-rate limits
and deadline. L1 verifies loaded touchdown at 57.962 s
at 1.83 N, 40 ms before expiry. L3 and R2 still verify
their returns and the preceding R1 touchdown is unchanged.
The full receiving triangle still has 21 missing endpoint
load samples. The recovery works after losing support
proof under the existing rules. These samples do not
certify continuous support.

Both target trials complete 12,700 physics samples with
zero held states and pass all command progress segments.
Measured-load feedback scores 292/303 and the
ground-directed trial scores 289/300. Both clear the
TRIPOD measured-return failure and retain the existing
route-level WAVE failures. The ground-directed recovery
uses the existing safety trigger and requires no new load
estimate to generate the descent. Raw contact and load
still determine whether it has landed.

The reusable ground recovery fitter is in
[ground_recovery_descent.hpp](../hexapod-server/include/control/ground_recovery_descent.hpp).
The support exchange test checks a tilted pose, last issued
joint continuity, a world-ground target, and rejection of
an upward target or insufficient time. All seven focused
CTests pass. The replay wiring and R1 load-feedback
variant remain test-local.

##### Qualify the L1 recovery across timing and stop requests

The replay wired to the shared fitter exactly reproduces
the ground-directed target digest
f94f18711ae63ed4ed2bdf754d5f6946a96238ba0fc6d0ef7fa9419d938d2aae.
The matching experimental binary preserves the 294/294
reference and digest
9d30c3aebc1ba6a810706a04c1dd8a642d99901f3951790f61bc06ede0b7078b.
The -5 ms WAVE entry finishes 296/300 and has a separate
unverified TRIPOD return. The +5 ms WAVE entry stops at
54.145 s of scenario time with native_phase_unavailable,
before the final TRIPOD boundary. Neither enters the new
L1 recovery. This screen does not qualify the recovery
across timing changes.

The stop test requests STAND 50 ms after the start of the
ground-directed descent, at server time 57.802 s. Its
first 11,360 physics samples match the uninterrupted
candidate exactly. STAND immediately interrupts L3, R2
and L1. At the end of the observed 170 ms interval L1
is still 16.54 mm above ground and the simulator's planar
speed is 249 mm/s. The uninterrupted candidate instead
has loaded L1 contact and is moving at 43 mm/s at the
same time. The stopped route exits with
missing_or_invalid_completed_state.

The original fallback also interrupts the same three
returns on the stop tick and exits with the same fault
5 ms later. This establishes a stop handoff failure
common to both return paths. Neither stop replay launches
another gait step or has a held physics sample.

Keep the fixed-time fixture as a regression case.
For the next simulation trial route a normal stop through
the active return owner. Remove travel demand and inhibit
new departures on the stop tick. Retain the support
anchors and bounded descents of already airborne feet
until loaded contact or the recovery deadline. Honor an
existing safety fault immediately. Retest the exact stop
fixture before screening a reversal and a general
event-triggered handoff.

Run builders, scenario receipts and scorecards are
archived under l1-ground-recovery in the campaign's
response-reservation/owned-body-continuation directory.

##### Route STAND through the active return owner (2026-12-01)

`TripodSupportExchange::reset(commanded_stop_us)` no longer
wipes an airborne measured return. On STAND it keeps the
active `WaveStepExecutor` descents and planted anchors,
sets `ReturnOwnership::Stop` with `targets_.return_owned` /
`preserve_measured_support`, and fills
`skip_measured_departure_` so no new booking can open.
Pending (not yet released) reservations are cancelled.
A zero-argument `reset()` still clears everything for safety
faults and recovery holds.

`control_pipeline` calls that stop handoff when mode is STAND,
then keeps `prepare` / `resolve` running while
`ownsActiveReturn()` is true even though `coordinate_gait`
(and therefore `exchange_enabled`) is false outside WALK.
`body_controller` applies measured return and plant targets
when `return_owned` is set, so the bounded descent continues
while walking is false.

Focused CTests: `test_tripod_support_exchange` (new
`checkCommandedStopRetainsActiveReturn`) and
`test_measured_handoff_coordinator` pass. The archived
`l1-ground-recovery/shared-fitter` stop physics fixture still
depends on experimental `HEXAPOD_TEST_*` trial-server patches
outside this tree; it was not re-scored here.

##### Timing / reversal and event-triggered return ownership (2026-12-01)

Generalize the stop owner into
`TripodSupportExchange::retainActiveReturns(now_us, reason)`
with `ReturnOwnership::{Stop,CommandChange,Event}`:

- **Stop** (STAND): zeros travel via
  `preserve_measured_support` and finishes airborne returns.
- **CommandChange** (reversal): planar command cosine
  `< -0.5` while a measured return is airborne. Keeps body
  demand; still inhibits new departures until the owned
  descent lands.
- **Event**: evidence loss mid-flight
  (`!usableMeasuredSupport` while a return is active)
  promotes the descent to ownership instead of wiping it.

`control_pipeline` tracks the previous exchange command and
calls `retainActiveReturns(..., CommandChange)` on reversal.
Ownership clears via `finishReturnOwnershipIfIdle()` once no
active measured return remains.

Focused CTests: `test_tripod_support_exchange` adds
`checkCommandChangeAndEventRetainActiveReturn`;
`test_measured_handoff_coordinator` still passes.

##### Paired stop / reversal timing window (2026-12-01)

In-tree H4-style short restored window at the exchange layer:
`checkPairedStopAndReversalTimingComparison` forks one airborne
measured return into uninterrupted / stop / reverse / wipe
branches and checks that stop and reverse preserve the same
`start_us`, inhibit competing departures, keep ownership for
the window, and differ on travel demand
(`preserve_measured_support` only for Stop). The wipe branch
still clears immediately.

`scripts/qualify_gait_handoffs.py` interruption audit now
accepts `[tripod-measured-stop-retain]` (and records
command/event retain markers) for
`wave-tripod-stop-in-flight` instead of requiring the legacy
wipe `interrupt` witness. The archived
`l1-ground-recovery/shared-fitter` stop tape remains blocked
on out-of-tree `HEXAPOD_TEST_*` trial-server patches.

##### In-tree stop / reverse physics screen (2026-12-01)

Rebuilt `hexapod-server` with `-j2` and ran the documented
group-return interruption cases (with
`--tripod-issued-start-at-ms 40735`):

| Case | Result | Notes |
| --- | --- | --- |
| `wave-tripod-reverse-in-handback` | **PASS** 252/252 | Handback reverse remains green on the owned tree |
| `wave-tripod-stop-in-handback` | **PASS** 252/252 | Legacy handback stop marker; six loaded feet in 15 ms |
| `wave-tripod-stop-in-flight` | **PASS** 249/249 | `stop-retain` owns L3/R2/L1; landings + restart swing |

`retainActiveReturns` is now idempotent for an already-owned
reason, and the pipeline hands STAND ownership on the rising
edge only (no per-tick retain spam). The interruption scorer
treats ownership that finishes the three landings and recovers
six loaded feet as verified, and exempts those bookings from
ordinary measured-return wipe scoring.

##### STAND dwell fusion + H4 nearby stop timing (2026-12-01)

Stop-owned STAND untilt opposes live tip with the walk tilt
correction (sticky through ownership clear) instead of holding
`pose=+meas`, which chased the delayed completed estimate and
could not cover the H4 ±5 ms stop neighbors with one latch/hold
policy. Ordinary STAND settle keeps hold-then-fade. Gate untilt
on commanded orientation identity, not lean-augmented pose.

H4 nearby timing on the in-flight stop path:

| Case | Result |
| --- | --- |
| `wave-tripod-stop-in-flight` | **PASS** 249/249 |
| `wave-tripod-stop-in-flight-5-early` | **PASS** 249/249 |
| `wave-tripod-stop-in-flight-5-late` | **PASS** 249/249 |
| Exchange-layer ±5 ms stop forks | `checkPairedStopAndReversalTimingComparison` |

Repeated-diagonal ±5 ms neighbors remain **PASS** 294/294.

##### H4 retain-gate / noninterference comparison (2026-12-01)

Short restored-window paired comparison (handoff engages vs never
triggers), checking held states and command progress together:

| Branch | Evidence |
| --- | --- |
| Paired target (`MeasuredHandoffCoordinator`) | Books the archived R1 window; measured-support retain gate holds every recorded approach (`SupportHorizon`); consecutive adequate proof opens `Release` |
| Passing comparison (coordinator) | Same feedback samples with no booking → stays `Idle`, `Action::None`, no active request |
| Paired target (`TripodSupportExchange`) | `reserve_measured_support` plants the donor until two unload samples, then starts the compact measured return without inventing stop/reversal ownership |
| Passing comparison (exchange) | Identical schedule without measured reservation leaves stance immediately with no plant / preserve / return ownership and does not inhibit a competing departure |

Focused CTests:
`testPairedRetainGateNoninterferenceComparison` in
`test_measured_handoff_coordinator` and
`checkPairedRetainGateNoninterferenceComparison` in
`test_tripod_support_exchange`.

##### H4 full-route clearance retain (2026-12-01)

Promotion-candidate retain on the measured-handoff opt-in stack
(`--tripod-measured-return --tripod-group-return` with the same
WAVE/TRIPOD exchange flags used for the interruption screens;
`--tripod-issued-start-at-ms 40735`). Defaults stay off.

| Case | Result | Notes |
| --- | --- | --- |
| `wave-tripod-repeated-diagonal` | **PASS** 294/294 | 12,700 samples; physics digest `9d30c3ae…` matches the archived passing comparison |
| `wave-tripod-repeated-diagonal-5-early` | **PASS** 294/294 | Timing neighbor; peak penetration 2.0 mm |
| `wave-tripod-repeated-diagonal-5-late` | **PASS** 294/294 | Timing neighbor; peak penetration 2.0 mm |

Loaded owned WAVE landings verified on all three. This retains the
294/294 clearance bar for the candidate; it does not promote the
opt-in flags to production defaults. Trace output:
`/tmp/hexapod-h4-diagonal-20261201b`.

##### Live MeasuredHandoffCoordinator caller (2026-12-01)

Opt-in only (`HEXAPOD_NATIVE_MEASURED_HANDOFF=1` / qualifier
`--measured-handoff`). Shadow logging without gating:
`HEXAPOD_NATIVE_MEASURED_HANDOFF_SHADOW=1` /
`--measured-handoff-shadow`. Both require
`--wave-support-exchange`. Production defaults stay off.

`BodyController` owns a `MeasuredHandoffCoordinator`. On
`WaveLoadTransfer::Started` it books the donor + receiving
triangle + exchange window. While that request is active it
feeds measured load / fitted swing / support-horizon feedback
on the donor tick only. Live mode makes the coordinator the
release authority (`Action::Release` commits the WAVE step);
shadow mode logs the same decisions without changing the
legacy two-sample release gate. STAND / non-WALK clears
`same_command`.

| Screen | Result |
| --- | --- |
| stop-in-flight (flags unset) | **PASS** 249/249 — default-off noninterference |
| repeated-diagonal + `--measured-handoff-shadow` | **PASS** 294/294 — one book, donor-only updates, Release then Return observed |
| repeated-diagonal + `--measured-handoff` | **PASS** 294/294 — live release gate exercised; still opt-in |

##### Body-path membership for the live caller (2026-12-01)

`body_within_path` is no longer hard-coded true.
`measuredHandoffBodyWithinPath` requires measured tip
`≤ kWaveSwingTiltLimitRad` and projected COM clearance
`≥ 0` inside the booked triangle using the exchange
margin/inset and JointFk toe geometry. Out-of-path tips or
COM force `Reason::BodyPath` (blocks release / requests
return). Defaults stay off.

| Screen | Result |
| --- | --- |
| stop-in-flight (flags unset) | **PASS** 249/249 |
| repeated-diagonal (flags unset) | **PASS** 294/294 |
| repeated-diagonal + `--measured-handoff-shadow` | **PASS** 294/294 — no `BodyPath` trips on this route |
| repeated-diagonal + `--measured-handoff` | **PASS** 294/294 — live gate with tightened membership |

Focused helper coverage is in `test_swing_trajectory`. Not
promoted to defaults.

##### Bounded return / replan on Action::Return (2026-12-02)

H3 asks that when the body path leaves its admissible range the
coordinator keep the remaining feet planted and use a bounded
return or replan. The lifecycle already emitted `Action::Return`;
the live caller now owns the first recovery depth under the same
opt-in flags (defaults stay off):

- While `Preparing` / `InFlight` / `Returning`, refuse a competing
  WAVE exchange book (`inhibitsNewDeparture`, live only).
- Exchange clear rules stay as before (pending / owns_swing /
  deadline). Holding the booked triangle across Returning planted
  receivers long enough to break the 294/294 diagonal retain.
- On the one-shot `Action::Return`, attempt one
  `fitGroundRecoveryDescent` replan into
  `WaveStepExecutor::replanBoundedReturn` using the coordinator's
  remaining return budget while the WAVE step is still active. If
  the fit is refused, the existing committed swing continues.
- Expose `ownsBoundedReturn` / `boundedReturnBudgetS` on
  `MeasuredHandoffCoordinator` for that return-budget contract.

Focused CTests: `test_measured_handoff_coordinator` (ownership /
budget / inhibit after Return) and `test_swing_trajectory`
(bounded replan keeps the donor). Not promoted to defaults.

### Locomotion review and implementation plan (2026-12-02)

The [longer-term locomotion roadmap](LOCOMOTION_ROADMAP.md) carries this work through qualification, a physical pilot, and terrain-aware navigation.

This review covers branch
cursor/h3-stop-return-owner-a600 at 1565308, with 007aab1
as the main checkpoint. Keep the measured handoff off by
default. The in-tree TRIPOD stop owner is worth retaining
as a simulation candidate. The live WAVE coordinator still
needs an integrated recovery and a terminal handback.

#### Evidence at the reviewed revision

Rebuilt the server and ran the five focused CTests for the
measured handoff, swing trajectory, support exchange preview,
TRIPOD exchange and body controller. All passed. Replayed
three routes with the archived final live settings and the
same simulator. Each run had zero held states.

| Route | Score | What the replay exercised |
| --- | ---: | --- |
| Repeated diagonal | 294/294, 12,700 samples | WAVE booking, release and a return request. Physics digest matches the archived comparison exactly. |
| Stop during TRIPOD flight | 249/249, 11,100 samples | Three retained returns, six loaded feet after 465 ms and a resumed swing. |
| Reversal during TRIPOD handback | 252/252, 11,100 samples | Existing handback reversal and resumed swing. No airborne command-change owner exercised. |

In the three live runs the WAVE return at 46.992 s logs
40 ms remaining and replanned=0. On the diagonal, the
executor lands at 47.032 s and the last coordinator
sample at 47.027 s is still Returning. The matching
physics digest proves retention of the reference behaviour
on that route. It supplies no evidence of a committed
recovery descent. The previous R1/L1 recovery and
57.802 s stop reproducer were different experiments.
The current green stop case enters STAND at 49.430 s of
scenario time. Treat coverage of the old stop as open.

#### Review findings in priority order

1. **The WAVE replan is evaluated after the executor consumes
   the sample.** The pipeline observes first, then the body
   controller passes that same sample to the replan. The
   executor rejects sample IDs at or below the last observed
   ID. This also means the executor can end on support loss
   before the coordinator sees the repairable event.
   The fitter is given the whole remaining time, then the
   executor adds landing grace on top. A successful replan
   must fit motion and confirmation inside one absolute
   deadline.
   [Observation order](../hexapod-server/src/control/control_pipeline.cpp#L947),
   [caller](../hexapod-server/src/control/body_controller.cpp#L2178),
   [replan check](../hexapod-server/include/control/wave_step_executor.hpp#L89).

2. **WAVE ownership can outlive the executor or finish before
   the executor's landing proof.** Exchange cleanup clears
   the receiving group and window but leaves an active
   coordinator in place. Its updates require those cleared
   objects, while new bookings consult its inhibit flag.
   The diagonal log shows the Returning state surviving
   to the tick before the executor lands. There is no
   executor outcome passed to the owner on that terminal
   tick. The opposite ordering is also possible. The
   coordinator's landing input is contact and load while
   the swing is active, without the executor's clearance,
   arrival and receiving-stance confirmation.
   [Cleanup](../hexapod-server/src/control/body_controller.cpp#L1324),
   [landing input](../hexapod-server/src/control/body_controller.cpp#L2133),
   [executor proof](../hexapod-server/include/control/wave_step_executor.hpp#L137).

3. **Stop, reversal and evidence loss have different coverage.**
   The successful stop owns active measured TRIPOD returns.
   WAVE still invalidates its executor when normal gait
   admission drops, and the body controller clears the
   coordinator outside WAVE. Within WAVE, same_command
   checks WALK mode alone. The TRIPOD reversal detector
   compares consecutive slew-limited planar commands.
   With the default 2 m/s² and a 5 ms tick, their change is
   at most 0.01 m/s. The detector needs a change greater
   than 0.0346 m/s when both speeds exceed 0.02 m/s and
   their dot product indicates a turn over 120 degrees.
   Smooth reversal can therefore pass through zero
   without raising the event. Event ownership also needs
   a policy for genuinely missing evidence. A group can
   retain on one branch and be retired immediately for a
   missing raw contact view on the next.
   [WAVE admission](../hexapod-server/src/control/control_pipeline.cpp#L778),
   [reversal detector](../hexapod-server/src/control/control_pipeline.cpp#L990),
   [TRIPOD evidence gate](../hexapod-server/src/control/tripod_support_exchange.cpp#L1124).

4. **The body check covers the current hull and tip.** It
   does not certify the booked world anchors and the
   achieved reach reserve through the remaining flight.
   The release fit uses a forecast of measured twist, but
   the live caller rebuilds its anchors on each query. It
   also stamps feedback with the command time. The owner
   needs the acquisition sample identity and age, a
   distinction between expected and measured motion, and
   explicit treatment of a receiver that moves or unloads.
   [Forecast anchors](../hexapod-server/src/control/body_controller.cpp#L1804),
   [membership](../hexapod-server/include/control/wave_swing_execution.hpp#L152),
   [feedback](../hexapod-server/src/control/body_controller.cpp#L2153).

5. **The stop result must keep independent completion gates.**
   The scorer's ownership_complete alternative can verify
   the interruption without checking resumed swing or the
   complete expected event shape. Keep a completed stop as
   positive evidence even if restart fails. A stop/restart
   case needs both verdicts for a pass. Check no competing
   departure and fresh load at handback explicitly.
   [Interruption scorer](../scripts/qualify_gait_handoffs.py#L1872).

#### Further work

| Batch | Engineering work | Exit evidence |
| --- | --- | --- |
| 1. Fix WAVE ownership and clock order | Move the release/return outcome exchange to a single pipeline tick boundary. Either request a replan before the observation is consumed or replace from an explicitly accepted current sample without consuming it twice. Use one absolute motion-plus-confirmation deadline. Feed executor commit, terminal landing and failed/expired results back on the same tick. Release requires commit acknowledgement. Finish or recover explicitly when the executor or its context ends. Clear the request and exchange context together. | A deterministic pipeline test commits a feasible same-tick return and rejects stale evidence and a one-tick-short budget. Failed commit, missed lift, hard expiry and successful landing each clear ownership once. A second reservation can book after terminal handback. |
| 2. Retain returns across command changes | Detect stop and reversal from the requested motion relative to the booked request before slew, including yaw and a frame-consistent heading change. Keep the admitted owner alive when normal gait admission drops. Reject new departures while settling. Bound the existing returns and give hard fault, torque cut and invalid actuator output priority. Define a conservative no-proof path for stale pose, invalid joints or missing raw contact. | An airborne WAVE and an airborne TRIPOD case each exercise stop and reversal. Verify zero new departures, measured ground return or explicit bounded recovery, fresh load before handback, and independent restart proof. Reproduce the named 57.802 s stop or preserve a deterministic equivalent with the same failure mechanism. |
| 3. Qualify the achieved support path | Store the booked world anchors and a body path envelope with the reservation. Compare the current pose and twist with the remaining reach and support horizon, including the servo response and landing confirmation. Preserve coherent stance targets while owning a return. Test the anchored vertical stance and ground-directed L1 recovery against matched alternatives. Use the existing margin and load gates. If considering backup support, require an independently proved reachable and loaded triangle. Keep interval impulse, endpoint contact and substep continuity separate. | One exposed simulation case logs a committed return and loaded touchdown within the original deadline. Preserve R1/L1 and their downstream handoffs. Count support gaps and detect excessive stance hold, missed lift, slip, sinking or late reacquisition. The previously unexercised full-route comparison remains a separate check. |
| 4. Make replay verdicts explicit | Score activation, admissible release, replan accepted/refused with reason, terminal result, loaded handback, support continuity, resumed gait and command progress as separate fields. Give each case an expectation for how many qualifying events it must exercise. Record revision, settings, 5 ms sample IDs, effective support identity and physics digest. Use small synthetic or restored cutpoints to iterate once the complete controller, estimator and plant state reproduces the reference suffix. | Seed negative cases for missing exposure, stale evidence, premature landing, unsupported interval continuation and failed restart. A replay cannot pass for a path it never enters. Preserve exact digest checks for unaffected routes. |
| 5. Requalify locomotion before considering promotion | Run the positive diagonal, its ±5 ms neighbors, the stop neighbors, airborne reversal, and the independent early/late WAVE entries. Compare equivalent settings with the observer off, shadow and live where the comparison is meaningful. Expand to existing forward/reverse, strafe, yaw, mixed-gait and stand/idle tests only after the focused cases pass. Inspect stride length, clearance, standing height, contact load, solver holds, speed, progress and control timing together. Diagnose unrelated fusion exits separately. | Full route and command coverage, unchanged penetration and joint limits, zero held states, existing 70% progress gate and the release-specific loaded-touchdown/support checks. No regressions in the passing comparison. Keep the experiment off through end-to-end software qualification and separate physical evidence. |

Start with batch 1 and the scorer assertions from batch 4.
Then exercise batches 2 and 3 on a compact positive fixture
before expanding the route matrix in batch 5. Keep the existing gait proposals, rate fitter,
estimator and physics solver. Consolidate authority around
the booked request and committed executor outcome. Avoid
using another phase offset, larger preload or longer
deadline to compensate for stale ownership.

##### Batch 1 ownership / clock slice (2026-12-02)

Landed under the existing opt-in measured-handoff flags
(defaults stay off; plant-hold-across-Returning not reopened):

- `WaveStepExecutor::replanBoundedReturn` accepts the current
  observed sample and refuses absolute budgets that cannot cover
  motion plus confirmation; exposes `takeLastOutcome()`.
- Live Return fits inside the absolute return deadline after
  reserving landing grace (no stacked grace beyond the deadline).
- `MeasuredHandoffCoordinator::acknowledgeCommit` /
  `finish(Terminal)` — release is provisional until commit;
  failed commit, missed lift, expiry, interrupt, support loss and
  landing each clear ownership once so a second book can proceed.
- Live caller finishes the owner from the executor terminal on the
  same donor tick and clears the WAVE exchange with it.

Focused CTests: `measured_handoff_coordinator` (commit ack +
terminal handback) and `swing_trajectory` (same-tick replan /
absolute budget). Batches 2–5 and full qualify re-matrix remain.

##### Batch 4 scorer assertions + batches 2–3 compact fixture (2026-12-02)

- Interruption scorer exposes independent `interruption_verified` /
  `restart_verified`, `fresh_load_at_handback`, `no_competing_departure`,
  and a `verdicts` map (activation, admissible release, terminal result,
  loaded handback, support continuity, resumed gait). Stop/restart cases
  need both gates; a completed stop remains positive interruption evidence
  if restart fails. Case expectations live in
  `TRIPOD_INTERRUPTION_EXPECTATIONS`.
- Synthetic unit test `qualify_handoff_verdicts`: positive ownership
  stop/restart plus negatives for missing exposure, competing departure,
  failed restart and premature departure.
- Compact positive C++ fixture on `measured_handoff_coordinator`: commit →
  inhibit competing book → same-tick absolute-budget return → two fresh
  loaded samples → terminal clear → restart book. Seeds batches 2–3 exit
  checks without reopening plant-hold or expanding the route matrix.

##### Batch 2 retain across command changes (2026-12-02)

- `classifyRequestedMotionChange` / `requestedMotionContinues` classify
  stop, planar reverse and yaw heading change from pre-slew requested
  demand (not slew-limited `cmd_twist`).
- TRIPOD retain uses that classifier against the previous requested
  demand; soft stop and yaw reverse take `CommandChange` ownership.
- WAVE books store `Request::booked_demand`; continuity vs that demand
  drives `same_command`. Owned InFlight/Returning handoffs survive WAVE
  admission drops (exchange triangle still cleared; plant-hold not
  reopened). Active owned `wave_step` stays usable when joints are valid.
- Compact fixture covers reverse-while-airborne → Return + inhibit +
  loaded handback. Batch 3 anchor/envelope checks remain separate.

##### Batch 3 booked anchors / envelope + batch 5 matrix contract (2026-12-02)

- `Request::BookedSupportPath` stores receiver world anchors, acquisition
  sample/time, margin/inset and horizontal drift limit at book.
- `assessBookedSupportPath` + coordinator feedback compare measured
  receivers; drift or unload counts `supportGapSamples` and requests
  Return (`BodyPath` / `SupportNotProven`) while Preparing/InFlight.
- Live book fills anchors from issued JointFk world toes; feedback prefers
  booked anchors over a rebuilt hull for path membership.
- Compact fixture: held path lands with zero gaps; drifted/unloaded
  receivers open a gap. Batch 5 `BATCH5_ROUTE_MATRIX` catalogues diagonal
  ±5 ms, stop neighbors and airborne reversal with expectation wiring;
  full sim screens deferred (no local server binary this turn).

Review replays and focused test logs were written to
/var/tmp/hexapod-locomotion-review.PxLfvo on the WSL
workstation.
