# Servo power characterisation campaign

Started: 2026-10-08. Owner context: supported physical robot, replacement
Servo 2040, verified relay, 5.2 V regulated supply, unloaded same-model spare
on L33/output index 5. Rigid physics and locomotion configuration are unrelated
to this campaign. Preserve the existing dirty tree.

Current hardware: installed L33 and R33 are connected again and have each
completed separate centring/visible-step trials. Paired-bench firmware is now
flashed and one near-centred pair hold plus one ~7° move/return completed.
Worst-case simultaneous centring, broader joint/load conditions and
all-channel enabling remain unqualified.
User-selected next order: L33 -> L32 -> L31, then add R33 -> R32 -> R31.
L32 has now completed its individual hold and visible step/return, with
positive command raising the femur/foot. L31's isolated hold and visible
step/return also completed; positive command swings toward the front.
R32 is the next unqualified individual joint. Group extension and
three/six-output qualification remain pending. See current order/status below.

Update 2026-10-10: user confirms 0 degrees forms a safe physical neutral
stance and requests sequential enabling followed by weight support. A new
zero-only sequential path is now implemented/software-tested, built and
flashed/verified with the rail physically off. One **supported 18-joint
zero-only sequence and 1 s hold completed**, with operator reporting all
looks great. No unsupported lowering or body-weight transfer was performed.
Prior firmware was backed up; installed extension passes rail-off checks.
Historical pending-group statements below describe the 2026-10-08 state;
see the new batch at the end for the current software/physical split.

## Question and present decision

Measure whether simultaneous servo commands fit the actual supply and
distribution path. Distinguish common rail power, PWM enable, initial
centering, later target changes, and loaded holding.

All-channel enable remains unqualified. The relay powers a shared rail;
disabling PWM does not remove a servo's supply. The onboard current sensor
measures aggregate rail current, not an individual joint. Confirm the number
of connected servos and exact model before using a no-PWM baseline as a tare.

The unloaded spare's 500 ms capture peaked at 1.561 A, dropped below 1 A by
153 ms, and averaged 0.077 A after 300 ms. Its shaft starting angle was unknown:
this event combines power-on and possible initial centering. It does not
measure pure electronics inrush or working current after a known angle step.
The immediate 1 A stop had censored settling. Prior aborted samples reached
2.087 A on installed L33 and 1.748 A on the spare; these are sampled peaks,
not bounds on the true instantaneous peak.

Raw observations: [first powered bring-up](FIRST_POWERED_BRINGUP.md),
`testing-baselines/hardware/l33-spare-settling-2026-10-08.json`, and
`testing-baselines/hardware/l33-unloaded-spare-2026-10-08.json`.

## Supply constraints

- User identifies a Nuofany UBEC-8A: 8 A continuous and advertised 16 A peak.
  Peak duration, thermal conditions and installed protection remain unverified.
- [Pimoroni](https://shop.pimoroni.com/products/servo-2040) specifies 10 A
  maximum continuous at the external terminals. A 16 A regulator peak claim
  does not establish a 16 A board-distribution rating.
- Relay contacts, cutoff, connectors, wire, fuse, battery and regulator
  transient response also constrain the path; the lowest verified rating wins.
- Illustrative fully coincident demand: 18 x 1.561 A is about 28 A, or about
  38 A using the installed joint's censored 2.087 A sample. These are arithmetic
  scenarios using aggregate samples, not measured totals or statistical bounds.
  Subtract a matched aggregate baseline before refining these projections.
- PWM phase offsets across a 20 ms frame do not guarantee separated motor
  acceleration currents, which persisted over a much longer interval here.

## Batch 1: separate startup from warm movement

1. Retain the frozen captures; add a read-only statistics tool and tests.
2. Keep the unloaded spare on index 5. Capture five independent cycles:
   500 ms at 0 rad after relay close, 500 ms at +0.02 rad with the rail kept
   powered, then 500 ms back at 0 rad. At most one PWM output is active.
3. Use the explicit unloaded envelope: 1 A normal sampled limit, 3 A absolute
   sampled limit, and stop after 100 ms of consecutively observed current
   above 1 A. Keep 4.5–5.5 V diagnostic voltage limits and watchdog/cleanup.
   This is not a loaded-servo policy or a continuous hardware current limiter.
4. Read current/voltage about every 10–15 ms. Preserve stopped trials as
   censored observations; do not silently rerun until five successes appear.
5. Record the reset/rail-off check between trials, script hash, command
   amplitude, connected-servo count, shaft visibility and trial identity.
   No multi-servo targets are sent in this batch.

Per phase report sample count, measured duration, current peak/mean/RMS,
minimum voltage, maximum sample gap, estimated electrical energy and I-squared
time, final-100-ms current, and observed settling below a declared threshold.
Integrals use interpolation between samples and cannot recover missed spikes.
Separate startup-plus-centering, warm step, warm return, and idle baseline.
Movement remains command-based until observed or measured at the shaft.

Across five trials report every result, success/stop counts, medians and
ranges. Five trials support exploratory comparisons, not a reliable p99 or
rare-event qualification. Compare baseline-adjusted aggregate current without
claiming per-servo instrumentation.

## Batch 2: make the statistics representative

- Make the spare shaft visible and leave it at a known tester midpoint to
  isolate electronics startup from position correction. Record the model label.
- Compare several bounded amplitudes/speeds and both directions, once the
  actual motion is verified. A 0.02 rad unloaded step cannot represent gait load.
- Measure each installed joint separately with the robot supported; establish
  pulse zero, direction, clearance, startup, warm motion and gravity holding.
- Repeat with a representative battery state, regulator temperature and
  wiring. Record ambient conditions and connector voltage drop.
- Add high-rate acquisition or an independent shunt/scope for short peaks.
  Host polling is adequate for the observed settling curve but can miss bursts.
- Track the existing relay-only two-second discharge gate separately; the
  later successful rail-off reading does not erase its scored timeout.

## Batch 3: compare enable schedules

Use measured trace overlap to compare one-at-a-time and small-batch PWM
arming delays, retaining one common rail close. Treat predicted totals as
planning estimates, then validate progressively with supported hardware:
one joint, one leg, and additional small groups after their individual tests.
Keep the initial target known and mechanically appropriate for each joint.

Default recommendation pending data: power the common rail with PWM off,
allow electronics to settle, then arm commands in measured stages. Avoid
another relay cycle for each joint; it repowers every connected servo.
The enable delay should follow the measured current-settling envelope, not
just one 20 ms PWM frame. A sequential scheme must also support the body and
respect emergency torque-off behavior before unsupported use.

Simultaneous enable needs representative measured group demand, minimum
voltage above each component's actual specified minimum, no board resets,
and verified continuous/peak ratings for the complete power path. Reserve
an explicit engineering margin and validate sustained loaded holding and
gait demand; supply protection trip is a failed trial. If the common rail
cannot carry working demand, staggering startup alone is insufficient;
revise power distribution or supply capacity before promotion.

## Progress and artifacts

- [x] Unloaded 500 ms peak/settling capture and verified shutdown.
- [x] Timed no-PWM baseline; retain the discharge-gate miss.
- [x] Read-only statistics and validation tests.
- [x] Five scored attempts: four startup/warm-step/return captures; one
  pre-capture handshake stop retained without replacement.
- [x] Separate rail-on/PWM-off, motor-enable and warm-motion capture using
  an explicitly requested bench-only firmware capability.
- [ ] Confirm installed models, connected count and shaft motion.
- [ ] Installed-joint and representative-load measurements.
- [ ] Measured schedule comparison and supported group validation.
- [ ] Decision on simultaneous enable and any power-system changes.

Each record includes date, dirty-tree revision, tool hash, hardware conditions,
current policy, target phases, raw samples, stop/cleanup result, and final
output/rail readback. No automatic retries, all-channel enable or production
threshold changes follow from these statistics.

## Batch 1 results — 2026-10-08

Tree: `bee95cd4b87831ef6c807e8f270130232448fa9a`, dirty campaign preserved.
Protocol 4. Bench tool SHA-256:
`98f3268b395ae89bb6c9cc9be4b9811a33ae984f7b8b87d6f3f7fec5d4862ba8`.
One unloaded spare PWM output, index 5; 0 → +0.02 → 0 rad, 500 ms per phase,
continuous rail power between phases. The shaft was not visible, so this is
commanded motion, not verified angular travel. Connected count and exact
servo model remain unconfirmed. No all-channel target or firmware change.

| Observation | Sampled peak current | Interpretation |
| --- | --- | --- |
| No-PWM powered baseline | 0.098 A | Aggregate mean 0.064 A over 187 ms |
| Earlier initial-positioning hold | 1.561 A | Unknown starting angle; settled near 0.077 A after 300 ms |
| Repeat power-up/start, four complete trials | 0.090–0.110 A; median 0.102 A | No repeat of the earlier large event |
| Warm +0.02 rad step | 0.102–0.110 A; median 0.108 A | Tiny unloaded requested move, about 1.15° |
| Warm return | 0.098–0.110 A; median 0.104 A | Same rail remained powered |

Repeat-phase time-weighted means ranged 0.047–0.075 A. Minimum powered
voltage across the completed repeat captures was 5.192 V. Largest within-phase
sample gap was approximately 15 ms: short current bursts can be missed.
The initial 1.561 A event's minimum voltage was 4.879 V; retain that result
as a different starting-condition cohort rather than averaging it away.

The evidence suggests initial position correction can dominate the observed
startup event. It does not prove pure electronic inrush is small, that the
shaft completed each step, or that loaded gait demand is comparable. Tiny
unloaded changes may be within mechanical deadband or finish between samples.
Several baseline-subtracted means are negative, exposing measurement and
baseline variability; do not treat them as negative motor demand or infer
precise per-servo idle current.

Trial 2 stopped at the HELLO/read-only handshake before any samples or target:
`Pico rejected or mis-sequenced a read-only request`; shutdown ACK was not
confirmed by that process. A subsequent reset and read-only check verified
all 18 outputs off, zero current and rail below 0.5 V. The current firmware
retains USB ownership for its 2 s host-liveness interval after a read-only
probe. Later attempts used 2.2 s idle separation after preflight, without
changing firmware or drive timeouts. This setup failure has no current
statistics and is not replaced by a fifth successful powered capture.

Two preflight deferrals occurred before targets/relay close; later readbacks
were 0.069 V and 0.063 V with zero current and all outputs disabled. Their
original generic error did not distinguish invalid readings from residual
voltage. The probe now reports those causes separately; gates are unchanged.
The prior relay-only 2 s discharge miss remains open, not overwritten here.

Final reset/readback: 18 outputs disabled, 0 A, downstream rail 0.075 V.
Both Pi bridge services remained inactive. The normal regulator-side cutoff
was left powered as requested; routine shutdown used the verified relay.

Artifacts: raw `trial-01.json` through `trial-05.json` and machine-readable
`analysis.json` under
[`testing-baselines/hardware/servo-power-statistics-2026-10-08`](testing-baselines/hardware/servo-power-statistics-2026-10-08/analysis.json).
Analysis includes phase energy, I²t, tail current, gap sizes, stop status,
preflight deferrals and final safe readback. WSL targeted CTests: 4/4 pass.
Pi native single-servo tests: 18/18; analysis tests: 6/6.

Decision: keep the measurement tooling; simultaneous enable remains
unqualified. Next obtain visible, known-angle motion and representative
installed-joint loads, then compare small-group enable schedules. Powering
the shared rail already powers every connected servo's electronics; staged
PWM enable separates position correction, not their supply startup.

## Batch 1b: separate rail power from motor activation — 2026-10-08

Pimoroni source audit confirms that `ServoCluster::enable()` applies command
pulses; `disable()` applies zero pulse length, not a power switch.
`value()`/`pulse()` also enable the channel. The shared supply reaches every
connected servo after relay close; actual motor drive is controlled internally
by each servo. Removing pulses is not guaranteed power isolation.
[Pimoroni servo state source](https://github.com/pimoroni/pimoroni-pico/blob/main/drivers/servo/servo_state.cpp),
[Servo 2040 schematic](https://cdn.shopify.com/s/files/1/0174/1800/files/servo2040_schematic.pdf?v=1648817752).

Prior bench captures enabled one PWM output before relay close. Their startup
phase therefore combined supply startup and possible motor position correction.
It is not a pure electronics-inrush observation. The existing no-PWM relay-only
trace is still useful but has its own retained discharge-gate miss.

Added opt-in HELLO bit 4, `BENCH_POWERED_BASELINE`, requiring isolated bench
bit 3 and target-watchdog bit 1. Ordinary driving and bench sessions without
bit 4 retain their behavior. The host requires bit 4 in the ACK before any
target or relay command; old firmware is rejected safely. No command ID,
payload shape or protocol version changed.

For the new test, select the one target while the rail is off, disable all
PWM, verify the zero enable mask, close the relay, and sample a 100 ms
powered/PWM-off plateau. Then command only the selected servo for 500 ms,
step +0.02 rad for 500 ms, and return for 500 ms without recycling the rail.
Every reading checks the expected enable mask. PWM-off measurements use
the normal 1 A sampled limit immediately; the 3 A / 100 ms motor-transient
allowance applies only after enabling. The 250 ms firmware target watchdog
is unchanged; reads/heartbeats do not refresh it. The host stops before
activation if preparation exceeds its 200 ms margin. The baseline is
bounded to 50..100 ms and does not assert a 100 ms settling dwell.

The user reconfirmed the same unloaded spare on L33/index 5, robot support,
shaft clearance and readiness at the cutoff. Preflash rail was 0.063 V,
0 A, all 18 outputs disabled; bridge services inactive. Preserved the current
2 MiB flash on the Pi at
`/home/volly/pico/servo2040-pre-powered-baseline-20261008.bin`, SHA-256
`d5f0ac6477900ce0896fe394d3f2987e85fb1e2f73bf028d1090a6de059ce420`.
Programmed and verified USB-only ELF SHA-256
`cfc917e51d9c8ee5738960a380efff5ff857aa292274877840245f128f3905ab`.
Postflash safe readback: all 18 disabled, 0 A, 0.060 V. No whole-body target
or all-channel enable was sent.

One supervised capture completed, shutdown confirmed:

| Phase | Samples | Observed duration | Mean aggregate current | Sampled peak |
| --- | ---: | ---: | ---: | ---: |
| Rail close, PWM off | 2 | 13 ms | 0.022 A | 0.043 A |
| Already powered, PWM off | 8 | 91 ms | 0.035 A | 0.090 A |
| Enable spare at 0 rad | 36 | 490 ms | 0.055 A | 0.098 A |
| Warm +0.02 rad step | 36 | 490 ms | 0.059 A | 0.114 A |
| Warm return | 36 | 490 ms | 0.058 A | 0.110 A |

The phase sample spans are shorter than scheduled dwell because serial work
and intervals occur around the first/last observation. Minimum voltage while
powered was 5.194 V. Largest within-phase gap was about 14 ms; immediate
inrush and brief motor pulses can be missed. The first rail-rise sample was
still 0.060 V, so do not report that as a powered-voltage sag. The 91 ms
PWM-off sample span is insufficient to satisfy the analysis tool's 100 ms
settling confirmation; it reports `settled_at_elapsed_s = null` honestly.

This capture does not reproduce the earlier 1.561 A event even when motor
enable is separated from rail close. It supports a starting-condition/position
correction hypothesis, not proof: the actual starting angle and shaft travel
remain unmeasured. The PWM-off mean is a whole-rail baseline from only eight
samples. Its approximately 20–24 mA mean difference from active phases is
exploratory, not a calibrated per-servo working-current figure. Do not multiply
whole-rail idle by 18 or treat the small step as representative loaded gait.

Final reset/read-only check: all 18 outputs disabled, 0 A, rail 0.069 V;
both bridge services inactive, verified relay used for routine power control.
Firmware host suites: 3/3; WSL relevant Python CTests: 5/5;
Pi-native bench tests: 25/25 and analysis tests: 7/7. Tests include old-firmware
rejection, baseline timeout before re-enable, immediate PWM-off current stop,
wrong-channel isolation, unchanged watchdog expiry and separate phase analysis.

Post-capture host hardening counts the 200 ms preparation margin from sending
the initial target, rather than receiving its ACK. A slow ACK cannot extend
that budget. No new powered run was made for this conservative correction;
the raw fixture retains the hash of the executable actually used. Current
bench tool SHA-256:
`20f5f9accead60a8cbed687ec2023f0707e6a58392b8dc2e17862cf04e7bdd13`.

Raw capture:
[`powered-baseline-trial-01.json`](testing-baselines/hardware/servo-power-statistics-2026-10-08/powered-baseline-trial-01.json).
Report:
[`powered-baseline-analysis.json`](testing-baselines/hardware/servo-power-statistics-2026-10-08/powered-baseline-analysis.json).

Decision: keep the separated diagnostic path. No simultaneous-enable
qualification or production driving change. Next make shaft motion visible,
establish a known initial position and compare activation with/without a
small position error; obtain new approval for any different amplitude or
loaded-joint test. Retain the earlier large transient as a separate cohort.

## Installed L33 reconnected — 2026-10-08

The operator unplugged the spare and restored installed L33 on output 6,
index 5. Reconfirmed supported robot, near-midpoint position, clearance and
readiness at the physical cutoff with the regulator powered. Starting angle
was visually approximate, not measured. Preflight: 18 outputs disabled,
0 A, 0.060 V; bridge services inactive. No firmware change was required.

One 100 ms hold at 0 rad, original immediate 1 A sampled-current limit,
10 ms polling delay, no transient allowance, no deliberate angle step.
The test stopped at 111 ms elapsed: aggregate current 1.861 A and rail
4.798 V, following low-current samples through 97 ms. The operator observed
the joint move towards its midpoint. Software confirmed relay-open and
all-output-disable shutdown. The complete 100 ms hold was not qualified;
the late peak censored settling. No automatic retry or angle-change test.

Observed movement supports initial position correction as a source of the
high current. It does not establish that the joint reached its target, that
the current would settle under installed load, or that a higher envelope is
acceptable. The voltage remained inside the 4.5..5.5 V diagnostic band;
current, not undervoltage, triggered the stop. Do not combine this installed
joint's censored capture with the quiet unloaded-spare cohort.

Reset/read-only final state: 18 outputs disabled, 0 A, rail 0.060 V.
An initial reset invocation had a quoting error; the identified OpenOCD
process was terminated and a correctly quoted reset completed. No further
servo command was sent. Raw record, software hashes, operator observation
and recovery details:
[`l33-reconnected-hold-2026-10-08.json`](testing-baselines/hardware/l33-reconnected-hold-2026-10-08.json).

Decision: retain the stop and visible response. Before another installed
test, confirm the resting position and whether motion was free of strain;
any repeat needs fresh approval. Do not inherit the spare's 3 A transient
allowance, claim a stall from this brief sample, or enable other joints.

### Same-limit repeat after near-midpoint confirmation

The operator confirmed L33 was near midpoint and that the preceding movement
was without strain, then explicitly approved one same-limit repeat. Preflight
passed with 18 disabled outputs, 0 A, 0.060 V; bridge services remained inactive.
The repeat again stopped at 111 ms elapsed: **2.071 A, 4.721 V**, following
low-current samples through 97 ms. Same 0 rad, 100 ms hold, immediate 1 A
stop, 10 ms polling delay; no transient allowance and no deliberate angle
step. Software shutdown confirmed. Reset/read-only final state: all 18
disabled, 0 A, rail 0.063 V. No further powered trial.

Starting visually nearer midpoint did not reduce the sampled peak. Both
installed trials remain censored before settling, not persistent-stall proof.
Observe whether the installed leg rotates back under gravity after torque-off;
visual midpoint alone is not measured position error at enable. Repeat motion
and strain observations are pending, and no return/drop behavior is assumed.
Record:
[`l33-reconnected-repeat-hold-2026-10-08.json`](testing-baselines/hardware/l33-reconnected-repeat-hold-2026-10-08.json).

Decision: stop repeated 100 ms probes. Clarify actual motion and torque-off
drift, servo model/current specifications and mechanical load before deciding
whether a different bounded observation is appropriate. Do not apply the
spare's higher allowance to the installed joint automatically or enable other
servos. The initial-position-correction explanation is still a hypothesis;
this repeat does not establish that proximity to midpoint prevents the peak.

### Explicitly approved 1-second / 3 A installed hold — completed

The operator requested a 3 A immediate sampled stop and 1-second hold, then
reconfirmed support, clearance and readiness at the cutoff. This is a new
reviewed envelope, not a retry of the 1 A gate or the unloaded spare's transient
policy. Added explicit `--extended-hold --hold-only` support up to 1000 ms;
ordinary phases remain capped at 500 ms and angle-step sequences cannot use
the extension. Defaults, firmware, 250 ms watchdog and voltage envelope are
unchanged. No separate transient allowance was used. Host tool SHA-256:
`867074c5305df593d062fa7a64125a89c6022e4da51d6b802c0b2d54534f9883`.
Pi-native bench tests: 29/29, including long-hold settling, immediate stops,
unchanged target/isolation, and rejection of implicit duration extensions.

Preflight: 18 disabled outputs, zero current, 0.066 V rail; both bridge
services inactive. One installed L33/index 5 hold at 0 rad completed,
74 samples including relay startup. No angle step or other output:

| Signal | Result |
| --- | --- |
| Sampled current peak | 1.312 A at 111 ms elapsed |
| First sample below 1 A after peak | 139 ms |
| Current continuously sampled below 0.2 A | From 167 ms through the end |
| Final 100 ms mean / peak | 0.062 / 0.098 A |
| Whole powered capture mean / RMS | 0.110 / 0.255 A |
| Minimum powered voltage | 4.925 V |
| Powered sample span / maximum gap | 998 / 14 ms |
| Approximate aggregate electrical energy | 0.559 J; sampled/interpolated |

The operator reports everything seemed fine and L33 definitely moved and
settled. Actual angle at rest and torque-off drop behavior were not measured.
This run provides evidence of a brief settling transient on the installed
joint, not sustained stall current. Its lower peak does not erase the earlier
1.861/2.071 A censored runs or establish an upper peak bound. The shared-rail
sensor is aggregate, and short excursions can be missed between samples.

Software confirmed relay-open and outputs-off cleanup. Final reset/readback:
all 18 outputs disabled, 0 A, rail 0.069 V. No further powered test.
Raw trace and analysis:
[`l33-installed-settling-2026-10-08.json`](testing-baselines/hardware/l33-installed-settling-2026-10-08.json),
[`l33-installed-settling-analysis-2026-10-08.json`](testing-baselines/hardware/l33-installed-settling-analysis-2026-10-08.json).

Decision: retain this completed one-joint hold and normal visible response.
Next consider a separately approved tiny warm angle change with the same
logging; do not carry the 3 A limit into every joint or production driving
automatically. Still unqualified: angular accuracy/direction, loaded gait,
other joints, aggregate multi-servo demand and simultaneous enabling.

### Explicit visible ~7-degree L33 step/return — completed, 2026-10-08

The operator requested a visible roughly 7-degree move and explicitly confirmed
support, clearance over the larger arc and return, and readiness at the cutoff.
One sequence commanded **0 -> +0.122 -> 0 rad**, 500 ms per phase, on installed
L33/output 6/index 5 only. The reviewed immediate 3 A sampled stop and
4.5..5.5 V powered checks were retained; no transient allowance or automatic
retry. The other 17 outputs stayed disabled.

An explicitly negotiated bench-only capability (`BENCH_VISIBLE_STEP`, bit 5)
was added and flashed first. It requires the existing single-servo bench and
target-watchdog capabilities. Firmware bounds this opt-in excursion to
0.125 rad; the host bounds it to 7 degrees. Ordinary bench bounds and normal
drive behavior are unchanged. Old firmware rejects before relay/targets;
the 250 ms target watchdog, single-output lock and absolute-angle bound remain.
Visible-step cannot combine with powered-baseline, unloaded/transient policy,
or the extended-hold mode. Protocol revision remains 4.

| Phase | Sampled peak / mean current | Minimum powered voltage | Final 100 ms mean |
| --- | --- | --- | --- |
| Initial hold | 0.110 / 0.057 A | 5.194 V | 0.061 A |
| +0.122 rad move | 0.693 / 0.084 A | 5.031 V | 0.054 A |
| Return to 0 | 0.608 / 0.094 A | 5.080 V | 0.074 A |

Current was continuously sampled below 0.2 A from about 56 ms after the
move's first sample and 70 ms after the return's first sample. These are
current-settling observations, not measured angular settling times. Maximum
sample gap was about 14 ms, so faster peaks remain unobserved. The aggregate
trace contains 108 phase samples plus 2 relay-startup samples. Electrical
energy integrated over the analyzer's phase windows was about 0.596 J;
this is shared-rail electrical input, not mechanical work.

The operator confirmed clearly visible movement: **positive L33 command
lowers the foot**, returning to 0 raises it back to the starting position,
with nothing unusual observed. This confirms this installed channel's visual
direction and return, not numerical angle accuracy, all-leg calibration or
ground-loaded behavior. The quiet initial hold does not erase earlier
1.861/2.071 A stops during initial position correction.

Software confirmed shutdown. Final reset/read-only check: **18 outputs
disabled, 0 A, rail 0.060 V**. No further powered trial. Firmware ELF SHA-256:
`a3c2ac2d80fc1d02b0dbcf197a1aacb00ab3ef5b26124d35f2cee2b73d696517`.
Host tool SHA-256:
`eae6cd15ae61711934b03bb6b4ca132c561b7657953f0f9d2c00c899b26169a3`.
Prior ELF preserved on the Pi at
`/home/volly/pico/servo2040-before-visible-step-20261008.elf`
(SHA-256 `cfc917e51d9c8ee5738960a380efff5ff857aa292274877840245f128f3905ab`).
Firmware host CTests 3/3, bench tests 33/33 (also run natively on the Pi),
and power-analysis tests 7/7 pass. Release USB firmware build and flash verify
passed. Existing worktree changes were preserved.

Raw trace and analysis:
[`l33-visible-step-2026-10-08.json`](testing-baselines/hardware/l33-visible-step-2026-10-08.json),
[`l33-visible-step-analysis-2026-10-08.json`](testing-baselines/hardware/l33-visible-step-analysis-2026-10-08.json).

Decision: retain the successful one-joint direction/return and electrical
capture. Next review mapping/clearance before qualifying other joints with
separately approved bounded trials, then plan staged group enabling. Do not
extrapolate one joint's current into approval to enable all 18 together;
initial correction, mechanical load and simultaneous peaks remain unknown.

### R33 centring and visible step — completed, 2026-10-08

The operator confirmed readiness/clearance and requested R33 be centred first.
R33 is output 3/index 2. Both tests enabled R33 only; L33 and the other 16
outputs remained disabled. No firmware change, regulator change, transient
allowance or automatic retry. Retained 3 A immediate sampled stop and
4.5..5.5 V powered checks, with 10 ms polling delay.

First, one 0 rad centring hold for 1000 ms (`--hold-only --extended-hold`)
completed. Peak aggregate current was **1.916 A at 125 ms**, minimum powered
voltage **4.798 V**. Current stayed sampled below 0.2 A from 167 ms onward;
final 100 ms mean/peak **0.049 / 0.082 A**. Approximate electrical energy
was 0.562 J, observed powered span 998 ms, maximum sample gap 14 ms.
Operator confirmed everything looked good and clearance remained. Shutdown
and final reset/readback: all 18 disabled, 0 A, rail 0.103 V.

Then one **0 -> +0.122 -> 0 rad** sequence, 500 ms per phase, completed.
Overall sampled peak **0.620 A**, minimum powered voltage **5.065 V**;
108 phase samples plus 2 startup samples were reported. Shutdown confirmed.
Final reset/readback: **all 18 disabled, 0 A, rail 0.149 V**. Operator reports
everything looked good: positive command appeared to **raise** the R33 foot,
return lowered it to the start. This differs from L33's positive-command
downward movement; record individual installed-joint directions rather than
assuming one Cartesian direction from the wire-angle sign. No calibration
or production sign change was made, and actual angle remains unmeasured.

**Trace limitation:** the executor truncated the step JSON output. Overall
summary/shutdown fields survived, but full phase history did not. Per-phase
peaks, current settling and energy cannot be scored for that step. Retain the
truncated text and explicitly summary-only artifact; do not feed it into a
complete-trace comparison or repeat powered motion merely to recover logs.
For future approved captures, retain the complete output at the source before
displaying a compact summary, or allocate sufficient executor output budget.

Records:
[`r33-centering-hold-2026-10-08.json`](testing-baselines/hardware/r33-centering-hold-2026-10-08.json),
[`r33-centering-analysis-2026-10-08.json`](testing-baselines/hardware/r33-centering-analysis-2026-10-08.json),
[`r33-visible-step-summary-2026-10-08.json`](testing-baselines/hardware/r33-visible-step-summary-2026-10-08.json),
[`truncated step output`](testing-baselines/hardware/r33-visible-step-truncated-output-2026-10-08.txt).

Decision: retain one-joint centring/return and visual-direction evidence.
5.2 V remains sufficient for these completed trials; no 6 V change justified
by these readings. R33 centring drew more than its warm step, reinforcing that
initial correction and small motion have different demand. Next implement
and test explicit two-output bench isolation before any separately approved
R33+L33 trial; single-servo firmware must not be bypassed via normal driving.
All-servo enable, simultaneous inrush and loaded gait remain unqualified.

### Pair-isolation software batch — complete, hardware pending, 2026-10-08

Scope: explicit two-output bench support, not a production-drive or regulator
change. No serial, servo, relay, reset or flash command sent in this batch.
The Pi was used only for mocked software tests in an isolated temporary folder;
its installed firmware and drive services were not changed.

Implemented:

- Opt-in capability `BENCH_SERVO_PAIR` (bit 6) requires the existing watchdog,
  rejects single-servo/baseline mode combinations, and keeps normal mode off.
- New command `0x1C` holds two canonical ascending joint IDs and angles in
  one ten-byte little-endian payload. Both are validated before either target
  changes; both PWM updates are staged before one load. First pair locks IDs
  and individual excursion origins. Invalid members refresh neither target
  nor watchdog. Ordinary 0.05 rad/visible 0.125 rad and absolute ±pi/4 bounds.
- Exact pair required for relay-on; unexpected third output or incomplete
  relay mask latches relay-open/all-output-disable shutdown. Other drive and
  enable paths are blocked. Reads/heartbeats cannot renew the 250 ms watchdog.
- `bench_servo_pair_supported.py` reuses the existing single-tool guarded
  supply/cleanup loop via atomic pair targets. Plan-only by default; two
  observed starts and arc/support/cutoff confirmations required for execution.
  Keep 3 A **total aggregate** maximum, not doubled per-joint allowances,
  4.5..5.5 V powered checks and 100..500 ms phases. No transient, baseline or
  extended hold for pairs. Missing firmware capability stops before actuation.
- Require a new complete-capture file, exclusively reserved before serial;
  save/fsync full history before emitting compact stdout. Interrupted pending
  artifacts are not proof of shutdown. Never overwrite a preceding result.
  Analyzer retains pair IDs and rejects pooled single/different-pair trials.

Validation:

| Screen | Result |
| --- | --- |
| Firmware host suites | 3/3 pass; added pair negotiation, bounds, atomic load, isolation, expiry tests |
| Pair Python tests, WSL / Pi | 13/13 on each; all mock-only, no real serial access |
| Existing single Python tests, WSL / Pi | 33/33 on each |
| Power-analysis tests | 8/8 pass |
| Selected bridge CTests incl. pseudo-USB async drive/faults | 8/8 pass |
| Server protocol-metadata test | Pass; dispatch count/payload contract updated |
| Release USB-only firmware build | Pass, not flashed |

Tree: dirty on `bee95cd4b87831ef6c807e8f270130232448fa9a`, prior changes preserved.
New local ELF SHA-256:
`422c5a0720401e2b0e01653208c1cbf55f3a20aaf5926ab41b4548096c6e2eea`.
Pair-tool SHA-256:
`08b2def5ac80e0e4a2d981ab5e62cea4715266dfd8e7026138b6a27369e0ddcb`.
Shared single-tool SHA-256:
`d9b95c0962661e679d1df96b5fd132fde6bb1f543a7a280dc1c8f6472eeb1b2c`.
Analyzer SHA-256:
`3fbf9d8438d95e682a2450ee3e8b8fb5311e0539efcd834c54a287b5d6285b4e`.
Protocol revision remains 4: new command is explicitly capability-gated,
existing payload sizes and default capability requests remain unchanged.

Next hardware milestones, each separately reviewed:

1. Preserve the installed image, approve reset/flash with supported robot and
   relay/output-off state, then verify boot/capability behavior with no targets.
2. One pair hold on R33/index 2 + L33/index 5, each at visually reviewed 0 rad,
   500 ms, immediate 3 A total sampled stop at 5.2 V. Initial correction may
   cause a stop even though each isolated servo passed; do not raise the limit
   or retry automatically. Both can drift after power removal.
3. Only after hold and observation pass, separately approve one simultaneous
   0 -> (+0.122, -0.122) -> (0, 0) sequence, 500 ms per phase, same envelope.
   The selected signs should lift both feet from observed individual directions;
   verify movement/return visually. No measured angle or body-load qualification.
4. Analyze the complete paired trace separately from one-output traces. Compare
   startup, hold, movement and return, minima/gaps/settling/energy and stops.
   Do not divide total current into invented per-servo measurements or promote
   directly to all-channel enabling.

Decision: keep tested bench extension, retain 5.2 V and existing protection
envelopes; pair physical test remains pending. No automatic hardware action.

### First near-centred R33+L33 pair hold — completed, 2026-10-08

The operator separately approved flash and one 500 ms hold, confirming
support, both joints clear near midpoint, 5.2 V regulator and cutoff readiness.
Preflash readback: 18 disabled, 0 A, 0.060 V; both bridge services inactive.
Preserved the previous installed-build ELF at
`/home/volly/pico/servo2040-before-pair-bench-20261008.elf`, SHA-256
`a3c2ac2d80fc1d02b0dbcf197a1aacb00ab3ef5b26124d35f2cee2b73d696517`.
Programmed the new pair ELF from `/tmp/hexapod-client-pair-20261008.elf`
and OpenOCD verification passed. ELF SHA-256:
`422c5a0720401e2b0e01653208c1cbf55f3a20aaf5926ab41b4548096c6e2eea`.
Postflash readback: 18 disabled, 0 A, 0.063 V. No unrequested outputs or
drive-service launch; earlier single-servo firmware image remains recoverable.

Executed exactly one pair hold, R33/index 2 and L33/index 5 at **0 rad for
500 ms**, with 3 A **aggregate** immediate sampled stop, 10 ms polling delay
and 4.5..5.5 V powered checks. No transient allowance, angle change or retry.
HELLO granted `0x46` (pair, watchdog, safe boot). Tool read exact two-output
mask throughout; other 16 disabled. Complete capture was saved at source
before compact stdout, resolving the preceding step's trace-truncation issue.

| Signal | Result |
| --- | --- |
| Aggregate sampled peak / mean / RMS | 0.106 / 0.062 / 0.065 A |
| Minimum / maximum powered voltage | 5.192 / 5.249 V |
| Final 100 ms mean / peak current | 0.063 / 0.075 A |
| Observed powered span / max sample gap | 495 / 15 ms |
| Approximate electrical energy | 0.160 J, shared-rail input, sampled/interpolated |
| Capture | 36 hold samples + 2 relay-startup samples, retained in full |
| Final reset/readback | All 18 disabled, 0 A, rail 0.106 V |

Operator reports **all looks good**. No actual joint-position feedback exists;
specific correction magnitude was not reported. This quiet near-centred hold
does not reproduce the isolated initial-position-correction peaks and cannot
qualify worst-case simultaneous centring, loaded holding or all-servo inrush.
It also does not split aggregate current into per-servo demand. Keep the
earlier 1.312..2.071 A isolated correction captures as distinct conditions.

Source file retained on the Pi:
`/home/volly/pico/r33-l33-pair-hold-20261008-01.json`, SHA-256
`850ddcb3da6c52acce930f2189146604be2288f46b1f1f1d912df6cb9c0a5462`.
Annotated full trace and analysis:
[`r33-l33-pair-hold-2026-10-08.json`](testing-baselines/hardware/r33-l33-pair-hold-2026-10-08.json),
[`r33-l33-pair-hold-analysis-2026-10-08.json`](testing-baselines/hardware/r33-l33-pair-hold-analysis-2026-10-08.json).
Pair tool/shared tool hashes unchanged from the software batch. Shutdown
confirmed, reset and read-only final state verified. No further powered trial.

Decision: keep this limited pair-hold pass at 5.2 V. Next separately approve
one 0 -> (+0.122, -0.122) -> (0, 0) step/return, 500 ms per phase with the
same 3 A aggregate stop, after fresh observation of both starts and arcs.
The tested signs should lift both feet; confirm visually. Do not raise the
regulator, increase current allowance, retry a stop automatically, or enable
additional joints from this hold alone.

### First paired ~7° upward step/return — completed, 2026-10-08

The operator separately reconfirmed robot support, both starts near centre,
clearance through both upward arcs and return, 5.2 V regulator and cutoff
readiness. Preflight: all 18 disabled, 0 A, rail 0.063 V; both bridge services
inactive. Firmware/tool hashes unchanged from the pair-hold batch; no flash
or production/configuration change was needed.

Exactly one sequence on R33/index 2 + L33/index 5:
**(0, 0) -> (+0.122, -0.122) -> (0, 0) rad**, 500 ms per phase. Same
3 A **aggregate** immediate sampled stop and 4.5..5.5 V powered checks,
10 ms polling delay, no transient allowance or retry. HELLO granted `0x66`
(pair, visible-step, watchdog, safe boot); exact two-output mask read throughout,
other 16 disabled. All commands and shutdown completed without a stop.

| Phase | Sampled peak / mean / RMS current | Minimum powered voltage | Final 100 ms mean |
| --- | --- | --- | --- |
| Initial hold | 0.094 / 0.062 / 0.064 A | 5.203 V | 0.064 A |
| Upward pair move | 1.565 / 0.166 / 0.329 A | 4.922 V | 0.052 A |
| Return | 1.569 / 0.167 / 0.323 A | 4.890 V | 0.086 A |

Current remained sampled below 0.2 A from about 140 ms after the first move
sample and 56 ms after the first return sample. These are electrical settling
observations, not angular settling measurements. Full capture: 108 phase
samples + 2 relay-startup samples, maximum gap about 15 ms. Approximate
shared-rail electrical input over analysis windows: 0.992 J; not mechanical
work. Both movement phases show appreciably more current than the initial
near-centred hold. Isolated comparisons are not matched statistical estimates:
L33 previously used the opposite motion direction, loads/starting positions
can vary and faster peaks remain unobserved. Do not infer separate joint
currents or extrapolate either peak or mean into all-channel enabling.

Operator confirmed **all looked good; both were observed to move correctly**
in response to the simultaneous-upward/return/strain question. Actual angles
are not measured. Software shutdown confirmed; final reset/read-only check:
**all 18 disabled, 0 A, rail 0.126 V**. No further powered trial.

Source capture on the Pi:
`/home/volly/pico/r33-l33-pair-step-20261008-01.json`, SHA-256
`28b5feaf0c7c4db0930ae98ef705ccc08bb5b9fca69b82928e4842f4f768e3cc`.
Complete annotated trace and phase analysis:
[`r33-l33-pair-step-2026-10-08.json`](testing-baselines/hardware/r33-l33-pair-step-2026-10-08.json),
[`r33-l33-pair-step-analysis-2026-10-08.json`](testing-baselines/hardware/r33-l33-pair-step-analysis-2026-10-08.json).

Decision: keep successful bounded R33+L33 hold/move/return at 5.2 V with the
existing envelope. No evidence here requires a 6 V change. Next qualify an
installed femur and coxa individually, with separately reviewed zero/direction,
clearance and starting correction, before expanding to staged groups. A tibia
pair on a supported body does not qualify body-support torque, other channels,
worst-case concurrent initial correction, loaded gait or all-servo startup.

### User-selected staged order and L32 initial hold — 2026-10-08

Requested order: **L33 -> L32 -> L31, then add R33 -> R32 -> R31**.
Qualify each new joint individually before its inclusion in a held group;
do not treat individual successes as approval to energize a full leg.
Current single/pair firmware cannot enable a trio or six-output group.
A separately tested explicit group/scheduling extension is required before
three/six-output stages; never bypass this through normal all-servo driving.
Keep current thresholds aggregate rather than multiplying by active count.
Requested enable order is not the same as canonical ascending wire order in
atomic target payloads.

| Joint | Index / physical output | Evidence so far |
| --- | --- | --- |
| L33 | 5 / 6 | Individual centring, ~7° return, and R33+L33 pair hold/move completed |
| L32 | 4 / 5 | Hold and ~7° move/return completed; positive command raises femur/foot |
| L31 | 3 / 4 | Hold and ~7° move/return completed; positive command swings toward front |
| R33 | 2 / 3 | Individual centring, ~7° return, and R33+L33 pair hold/move completed |
| R32 | 1 / 2 | Included in supported sequential-zero trial; individual visible step/sign pending |
| R31 | 0 / 1 | Included in supported sequential-zero trial; individual visible step/sign pending |

For L32, the operator accepted the midpoint/clearance/support/cutoff screen
and the next single-joint centring step. Preflight: all 18 disabled, 0 A,
rail 0.063 V; both bridge services inactive; installed pair ELF and current
shared bench tool hashes checked. No flash, regulator change, transient
allowance or automatic retry. One **0 rad, 1000 ms** hold on L32/index 4
only, explicit extended-hold option, 3 A immediate aggregate sampled stop,
4.5..5.5 V powered checks and 10 ms polling delay. HELLO `0x0E`; only that
output read enabled, other 17 remained disabled. Full 72 hold samples plus
2 relay-startup samples retained without output truncation.

| Signal | Result |
| --- | --- |
| Sampled peak / mean / RMS current | 0.191 / 0.064 / 0.077 A |
| Minimum powered voltage | 5.177 V |
| Final 100 ms mean / peak | 0.049 / 0.098 A |
| Observed powered span / maximum gap | 998 / 14 ms |
| Approximate electrical input | 0.334 J; aggregate, sampled/interpolated |
| Final reset/readback | 18 disabled, 0 A, rail 0.072 V |

No sampled value exceeded 0.2 A. Operator **did not notice movement**, thought
it might already be close enough, and heard the relay open/close. Do not
claim measured midpoint, angular settling or physical movement from the
command echo/enable mask or low current. No angle-change sequence was run.
Shutdown confirmed; no further powered command.

Full record/analysis:
[`l32-centering-hold-2026-10-08.json`](testing-baselines/hardware/l32-centering-hold-2026-10-08.json),
[`l32-centering-analysis-2026-10-08.json`](testing-baselines/hardware/l32-centering-analysis-2026-10-08.json).

Decision: retain electrical hold completion and its limited visual evidence.
Next separately review L32's complete ~7° arc and return before one visible
single-joint step, same voltage and aggregate stop. Observe direction and
return rather than assuming them from L33. No left-leg group or right-leg
addition is authorized by this hold.

### L32 visible ~7° move/return — completed, 2026-10-08

After separate whole-arc/cutoff readiness confirmation, one L32/index 4
sequence completed: **0 -> +0.122 -> 0 rad**, 500 ms per phase, immediate
3 A aggregate sampled stop, 4.5..5.5 V powered checks, 10 ms polling delay.
Preflight: 18 disabled, 0 A, rail 0.063 V; bridge services inactive and
firmware/tool hashes unchanged. HELLO `0x2E` (single, visible, watchdog,
safe boot); only L32 enabled. No transient allowance, new firmware, retry,
group or other-joint command. Full 108 phase + 2 startup samples retained.

| Phase | Sampled peak / mean current | Minimum powered voltage | Final 100 ms mean |
| --- | --- | --- | --- |
| Initial hold | 0.106 / 0.065 A | 5.194 V | 0.057 A |
| +0.122 rad move | 0.709 / 0.128 A | 5.062 V | 0.094 A |
| Return | 0.546 / 0.101 A | 5.097 V | 0.055 A |

Current remained sampled below 0.2 A from about 70 ms after the first move
sample and 56 ms after the first return sample. Max sample gap about 14 ms;
approximate shared-rail electrical input across analysis windows 0.750 J.
These are electrical, not angular, settling/work measurements; faster peaks
remain unobserved and aggregate current is not per-servo sensing.

Operator reports **all looked good; moved upwards then back downwards**.
Positive L32 command therefore raised the femur/foot and the 0-rad return
lowered it back. This supplies the visible motion/direction missing from its
quiet initial hold. Actual angle accuracy and loaded femur/body-support
torque remain unmeasured/unqualified. Do not infer all joints share this sign:
positive L33 lowered the foot in its isolated test.

Software shutdown confirmed. Final reset/read-only check: **18 outputs
disabled, 0 A, rail 0.083 V**. No further powered action. Full trace/analysis:
[`l32-visible-step-2026-10-08.json`](testing-baselines/hardware/l32-visible-step-2026-10-08.json),
[`l32-visible-step-analysis-2026-10-08.json`](testing-baselines/hardware/l32-visible-step-analysis-2026-10-08.json).

Decision: keep this bounded individual L32 result at 5.2 V. Next is L31/coxa,
index 3/output 4, beginning with a separately reviewed isolated centring hold.
Review its horizontal arc and nearby legs/body rather than inheriting L32's
vertical clearance. No trio or six-output enabling until explicit group
isolation/scheduling support is implemented/tested and each stage approved.

### L31 isolated centring hold — completed, 2026-10-08

After independent midpoint/horizontal-clearance/support/cutoff readiness,
one **0 rad, 1000 ms** hold completed on L31/coxa/index 3/output 4 only.
Supply remained 5.2 V; immediate 3 A aggregate sampled stop, 4.5..5.5 V
checks, 10 ms polling delay, extended-hold option and 250 ms target watchdog.
Preflight: 18 disabled, 0 A, rail 0.060 V; both bridge services inactive,
installed firmware/shared tool hashes unchanged. No flash, retry, transient
allowance, angle step or other-joint command. HELLO `0x0E`; exactly one
output enabled. Full 72 hold samples plus 2 startup samples retained.

| Signal | Result |
| --- | --- |
| Sampled peak / mean / RMS current | 0.125 / 0.063 / 0.072 A |
| Minimum powered voltage | 5.194 V |
| Final 100 ms mean / peak | 0.052 / 0.098 A |
| Observed powered span / maximum gap | 998 / 14 ms |
| Approximate electrical input | 0.329 J; aggregate, sampled/interpolated |
| Final reset/readback | 18 disabled, 0 A, rail 0.161 V |

Operator reports **nothing unusual**, and thinks L31 was already near
midpoint. No definite movement observed; low current and command echo do
not prove actual midpoint, angular settling or direction. Software shutdown
confirmed, relay open; no routine physical-cutoff toggle requested.

Full trace/analysis:
[`l31-centering-hold-2026-10-08.json`](testing-baselines/hardware/l31-centering-hold-2026-10-08.json),
[`l31-centering-analysis-2026-10-08.json`](testing-baselines/hardware/l31-centering-analysis-2026-10-08.json).

Decision: keep the bounded electrical hold result. Next separately approve
one L31 ~7° move/return after reviewing its horizontal arc and adjacent
legs/body; observe direction rather than assuming the femur/tibia sign.
No left-leg trio, right-leg addition or all-channel power qualification.

### L31 visible ~7° move/return — completed, 2026-10-08

After separate horizontal-arc/cutoff readiness approval, one L31/index 3
sequence completed: **0 -> +0.122 -> 0 rad**, 500 ms per phase, immediate
3 A aggregate sampled stop, 4.5..5.5 V powered checks and 10 ms polling delay.
Preflight: 18 disabled, 0 A, rail 0.063 V; both bridge services inactive,
firmware/shared tool hashes unchanged. HELLO `0x2E`; exactly one output
enabled. No flash, transient allowance, retry, group or other-joint command.
Full 108 phase samples plus 2 relay-startup samples retained.

| Phase | Sampled peak / mean current | Minimum powered voltage | Final 100 ms mean |
| --- | --- | --- | --- |
| Initial hold | 0.114 / 0.062 A | 5.192 V | 0.073 A |
| +0.122 rad move | 0.876 / 0.123 A | 5.008 V | 0.060 A |
| Return | 0.697 / 0.126 A | 5.074 V | 0.054 A |

Maximum sample gap about 14 ms; approximate aggregate electrical input
across analysis windows 0.791 J. Sampled current settled below 0.2 A in
each movement phase; these are electrical, not angular, settling measures.
Faster peaks and actual joint angles remain unmeasured.

Operator confirmed **visible movement toward the front, then backward to
the initial position**. Positive L31/coxa therefore swings toward the front.
The response did not separately assess sound/strain; do not invent that
observation. Software shutdown confirmed; final reset/read-only check:
**18 disabled, 0 A, rail 0.190 V**. Relay open, no further powered action.

Full trace/analysis:
[`l31-visible-step-2026-10-08.json`](testing-baselines/hardware/l31-visible-step-2026-10-08.json),
[`l31-visible-step-analysis-2026-10-08.json`](testing-baselines/hardware/l31-visible-step-analysis-2026-10-08.json).

Decision: keep the bounded individual L31 result and observed sign/return.
L33/L32/L31 now each have individual hold/move evidence; this does not
qualify their simultaneous operation or loaded support. R33 already has
individual/pair evidence; next unqualified individual is R32/index 1/output
2, beginning with a separately reviewed centring hold. Three/six-output
operation still requires explicit group isolation/scheduling implementation,
tests and fresh physical approval; do not bypass pair-only firmware.

### Sequential neutral software batch — 2026-10-10

User confirms zero degrees is the mechanically safe neutral stance. The
next objective is staged supported centring, then separately qualified load
transfer; a hand-held airborne startup and unsupported lowering were not run.
The software part made no physical command, flash, regulator change or
production driving change. Subsequent separately approved rail-off install
is recorded below. Existing dirty work remains preserved.

New explicit HELLO bit 7 (`0x86` ACK including watchdog/safe boot) and
`SET_BENCH_NEUTRAL_STAGE` (`0x1D`, one byte) admit **only 0 rad**. The fixed
18-joint order preserves L33,L32,L31 then R33,R32,R31 and repeats for L2/R2,
L1/R1. Stage 0 means no PWM. Counts advance only by one, at least 500 ms
apart; malformed, skipped, early or backward stages never refresh freshness.
Unexpected outputs/missing prior members latch all-off/relay-off. Ordinary
angles, all-to-mid, calibration and enable masks cannot bypass this mode.
Relay-off/all-off also latch against delayed re-arm. The unchanged 250 ms
target watchdog and an additional 60 s absolute supervised-session deadline
are enforced locally in firmware.

New `bench_neutral_stance_supported.py` is plan-only by default, with explicit
prefix count (default 3, maximum 18). It closes the common rail once with
PWM off, records baseline, then adds each output at zero. In addition to
the minimum dwell, each 150 ms current window must have spread <=0.15 A
and remain <=previous steady aggregate baseline +0.2 A. If no settlement
within 3 s, stop rather than advance. Preserve the reviewed immediate
**3 A total sampled stop**, 4.5..5.5 V checks and 5.2 V supply; no guessed
larger current envelope. These stability limits are conservative diagnostic
stop conditions, not new physical power ratings. Final hold is bounded to
10 s maximum, host session to 50 s. No automatic retry or threshold raising.

Fresh confirmations are required for fixed support, whole-body clearance,
verified neutral and operator at cutoff. The final timed end or any fault
removes torque: do not place it unsupported during this first sequence.
Full machine-readable trace is reserved at source before actuation (new
0600 file, no overwrites) and saved before compact output. Analyzer keeps
rail baseline, each stage and final hold separate, and refuses pooling with
single/pair or different-prefix trials. Aggregate/command-echo limitations
remain: no actual joint feedback, per-servo current or fast-spike bounds.

Software checks: native firmware suites 3/3, Python bench suites 63/63
(17 new neutral tests), analysis 9/9, Release USB-only firmware build passed.
Selected bridge CTests 7/7 and server protocol metadata 1/1 passed. Native Pi
bench/analysis tests also pass. Physical flash/readback completed below;
One powered staged-centering trial completed below; true USB cold boot,
loaded stance and load-transfer gates remain open.

Next physical sequence: confirm rail physically off and robot on fixed
support; back up/flash/verify the new firmware; read all outputs disabled
and relay open; then separately approve a bounded supported sequence.
Preserve stops as scored observations. Only after its geometry and aggregate
hold current pass should we review lowering onto feet with a catching sling
or platform; the timed stop must not cause an unsupported fall. Remaining
individual direction/limit tests, sensor mounting and powered gait are still
open even if the neutral pose is achieved.

#### Rail-off install/readback — completed, 2026-10-10

Operator freshly confirmed physical servo power **OFF** and the robot on
fixed support. Both Pi bridge services stayed inactive. Preflight and
pre-flash readbacks: 18 disabled, 0 A, rail 0.060 V. Read the complete 2 MiB
existing flash into `/home/volly/pico/servo2040-before-neutral-20261010-01.bin`
on the Pi, size 2097152 bytes, SHA256
`6c9cdb1ed0a6fb705f352bb8e10b0a7497e258426fcf941e561203bad07b54f8`.
Installed `/tmp/hexapod-client-neutral-20261010.elf`, SHA256
`668d4bfe682161a84876925cff62b6af5a3b3dba057ca29c950c3788aa57f9c1`,
using the verified Pi GPIO SWD configuration. OpenOCD reported **Verified OK**,
reset and exited successfully. This is not a true USB cold-power-cycle check.

New rail-off `--require-neutral` probe granted `0x86`: 18 disabled, 0 A,
rail 0.060 V. It sends HELLO/read requests only, no stage or relay command.
Reset cleared that watchdog-backed ownership; normal rail-off readback again
showed 18 disabled, 0 A, rail 0.060 V. Both bridge services remain inactive.
No servo target or relay-on command was sent. Native Pi tool tests do not
open the real serial port.

Tools staged in isolated `/tmp/hexapod-neutral-bench.9sma0Q/hexapod-pi-bridge/`;
neutral tool SHA256
`edfb5ae90bf0d8e0937db30ff20c8e85c0cb981e840c4fc3def05eb1fdc9dfc0`.
Next is a freshly approved bounded **supported** zero-only sequence at
unchanged 5.2 V/3 A sampled stop. Keep the fixed support throughout; review
geometry/current before any separate caught weight-transfer trial. This
install does not qualify any new individual joint sign, floor stance or gait.

#### First supported 18-joint neutral sequence — completed, 2026-10-10

Operator approved after the supply-on/whole-body-clearance/cutoff screen,
with the instruction to keep fixed support throughout. Preflight: 18
disabled, 0 A, rail 0.060 V; services inactive and firmware/tool hashes
matched the installed extension. Ran once: stage 0 rail-on/PWM-off baseline,
then all 18 zero-degree joints in fixed order, one at a time, each after
the previous current settled. No new firmware, retries, angle changes,
regulator changes or current-limit increases. Immediate aggregate sampled
stop remained **3 A**, powered voltage checks 4.5..5.5 V, polling delay
10 ms; final supported hold **1000 ms**. HELLO grant `0x86`.

Every stage settled under the baseline-relative rule in about 0.51–0.54 s.
The last stage settled about 9.76 s after start; the final hold added 1 s.
Each readback matched the exact enabled prefix. This is sequential enable,
not qualification of simultaneous 18-servo startup.

| Signal | Result |
| --- | --- |
| Peak aggregate sampled current | 2.239 A during stage 16, adding R13/index 14 |
| Minimum powered voltage | 4.646 V during that same stage |
| Other notable centring peaks | R32 2.040 A / 4.669 V; L12 1.916 A / 4.706 V |
| All-18 supported hold mean / peak | 0.210 / 0.261 A |
| All-18 hold minimum voltage | 5.169 V |
| Hold final 100 ms mean current | 0.199 A |
| Largest sample gap | About 16 ms |
| Approximate electrical input over analysis windows | 10.96 J, aggregate sampled/interpolated |
| Final reset/readback | 18 disabled, 0 A, rail 0.178 V |

Joint names identify the newly added channel, not individual sensed current.
The startup voltage dips remained within the diagnostic envelope but leave
less margin for loaded demand; do not infer supply capacity from the quiet
unloaded hold or silently change to 6 V. Faster peaks remain unobserved.
Analyzer `settled_at_elapsed_s` uses its default absolute 0.2 A threshold,
unlike the runtime's previous-baseline +0.2 A criterion. Null absolute
settling timestamps in later stages are not failed runtime stages.

Operator reports **all looks great**, in response to the six-leg neutral
pose/wrong-joint/catching/buzzing/strain screen. Retain that visual assessment;
actual angle accuracy, individual signs/limits and foot-load support remain
unmeasured. Tool shutdown confirmed; relay reopened and outputs disabled,
then reset/read-only confirmed the final safe state. No further powered run.

Raw capture retained unchanged both on Pi
`/home/volly/pico/neutral-supported-20261010-01.json` and locally:
[`neutral-supported-2026-10-10-01.json`](testing-baselines/hardware/neutral-supported-2026-10-10-01.json),
SHA256 `2d227d7061637b3ece9e89d1f3bdc46d13026f1825ab77db11331115e297a905`.
Separate [analysis](testing-baselines/hardware/neutral-supported-analysis-2026-10-10-01.json)
and [annotated record](testing-baselines/hardware/neutral-supported-record-2026-10-10-01.json)
retain hashes, approvals, limitations and readback without modifying the source.

Decision: keep this supported sequential neutral result. **Not a loaded
stance test.** Next review a short weight-transfer hold with a catching sling
or low support under the chassis, so timed or safety torque-off cannot cause
a fall. Provide a clear all-joints-ready cue before the operator transfers
weight, and bounded remaining hold time; do not ask them to infer readiness
from relay timing. No automatic retry, unbounded hold, gait or unsupported
lowering is authorised by this result.

#### Caught weight-transfer coordination — prepared, 2026-10-10

The operator requested sequential neutral centring, then lowering onto the
feet, raising on a cue, and only then routine torque removal. The host-only
`bench_neutral_stance_supported.py --operator-guided-transfer` extension
preserves installed zero-only firmware, 3 A immediate sampled stop,
4.5..5.5 V powered checks, 250 ms watchdog and absolute 50 s host / 60 s
firmware deadlines. No gait or production driving change.

Explicitly select all 18 joints, `--hold-ms 30000`, the existing readiness
confirmations and `--confirm-catch-support`. After sequential settlement,
the tool emits `neutral_ready_transfer_window`. At 10 s it emits `raise_now`,
leaving about 20 s to raise and confirm. A single `raised` newline on live
stdin permits routine shutdown; `stop`, disconnect, invalid/premature input,
electrical fault or missing raised confirmation at 30 s forces shutdown.
Slow centring that leaves insufficient session time refuses the transfer.
Nonblocking input does not interrupt watchdog refresh. A catch/support is
mandatory: fault or deadline torque-off can occur before the operator raises.
Chat/SSH cue latency is part of this short supervised test, not a real-time
safety mechanism. Do not attempt walking or infer measured servo positions.

Local tests: 69 bench tests plus 9 capture-analysis tests pass; native Pi
neutral tests pass (22 plus source-header check skipped in standalone bundle).
The shared order check passed locally. Pi staging:
`/tmp/hexapod-transfer-bench.ATEZQD/`, tool SHA256
`bd90272d38beddd03d794d9ef1d43fca18d0c01256e6a53a41a8708ba2d7de60`.
Read-only preflight: both bridge services inactive, 18 outputs disabled,
0 A, rail 0.063 V. Installed firmware checksum remains
`668d4bfe682161a84876925cff62b6af5a3b3dba057ca29c950c3788aa57f9c1`.
**Loaded transfer not yet run**; preserve separate raw capture and operator
observations when approved. Completing the routine alone is not load or gait
qualification.

#### First guided-transfer attempt — deadline stop, 2026-10-10

Fresh readiness confirmed support, catching support, clear legs and cutoff
operator. One run, no retry. All 18 stages settled at zero in about 9.71 s.
The host emitted ready at 9.715 s and raise at 19.720 s. Both messages arrived
in one chat-side poll; no operator lower cue was issued. The operator was
told not to lower, to keep/raise support and reply raised. That reply arrived
after the routine's 30 s hold deadline, so the tool correctly stopped with
`bench_neutral_stopped`, reason missing raised confirmation, and confirmed
relay-open plus all outputs disabled. This is a coordination failure, not
an electrical-limit trip; do not count it as a completed load trial.

Aggregate centring peak **2.095 A**, powered minimum **4.726 V** (stage 17,
new R12/index 13). Recorded all-18 hold lasted 29.986 s, mean **0.132 A**,
peak **0.188 A**, minimum **5.189 V**. These low sampled values cannot prove
whether the operator transferred load; observation was requested separately.
No measured angle or load feedback. The operator confirmed raised/supported.
Reset/read-only final state: **18 disabled, 0 A, 0.0747 V**; both bridge
services inactive. No second powered run was made.

Raw [source](testing-baselines/hardware/neutral-weight-transfer-2026-10-10-01.json),
SHA256 `b58e576bd628dc9c79ff122f92c916b28a00b2d7e89541ed9ca9ce2a860f356e`,
is preserved unchanged. Separate
[analysis](testing-baselines/hardware/neutral-weight-transfer-analysis-2026-10-10-01.json)
and [record](testing-baselines/hardware/neutral-weight-transfer-record-2026-10-10-01.json)
retain the censored status and timing rather than treating elapsed hold as
qualification.

Decision: keep the successful centring and deadline-shutdown evidence;
loaded stance remains pending. Chat-mediated cue/confirmation is not timely
enough for this short window. Before another caught transfer, provide live
operator-visible local cues/countdown/control (or a present human supervisor)
and test that control path without hardware. Do not remove safety deadlines
or relax electrical checks to compensate for chat delay.

#### Local LED/console cues — installed; rail-off rehearsal passed, 2026-10-10

The operator confirmed six LEDs visible, physical servo supply OFF and robot
supported. No powered movement was authorised or performed in this batch.
Replaced chat-only timing with shared `neutral_bench_cues.py` instructions:
2 Hz flashing blue = keep supported/centring, green = lower gently (10 s),
amber = raise/support now (20 s remaining), red = stop. Six-to-one lit-LED
countdown accompanies a per-second console countdown. Only flashing green
is a lower cue; steady boot green is not. Colours are instructions, not proof
of measured angles, torque, contact load or relay state.

Guided execution requires local cues and interactive stdin. Operator types
`raised` directly in the supervised Pi/SSH console once back on support,
not through this chat. Pipe/chat-only launch is refused before serial or
capture creation. All prior fixed support, clearance, neutral, cutoff and
catch confirmations remain mandatory. The 3 A immediate sampled stop,
4.5..5.5 V checks, 30 s maximum transfer window, 50 s host / 60 s firmware
deadlines and 250 ms freshness are unchanged. Faults still remove torque
before confirmation; catch support is mandatory. No retry or hold extension.

Firmware-local neutral watchdog/liveness, relay/all-off and mask shutdown
overrides LEDs to red. Late non-red writes are rejected after the fault
latches, so queued green cannot overwrite stop. Cue reads/writes do not
refresh target freshness or arm outputs. Read-only neutral-only `0x1E`
contract `1,6,1` lets the tool refuse older firmware **before stage/relay-on**.
Normal-drive LED semantics and existing protocol payloads are unchanged.

Retained full 2 MiB previous flash backup; verified the previous ELF, then
programmed the new image with **Verified OK** and reset, with physical servo
power OFF. New ELF SHA256
`9ae82dcd069e08b735e0bd60e32c4e2705eeb0c5db780e0bff1a04172d5b3924`.
Read-only capability probe returned `0x86`, cue version 1 and override true;
18 disabled, 0 A, rail 0.063 V. Reset after that watchdog-backed ownership
probe before the separate safe-boot-only rehearsal. Both bridge services
remain inactive; no normal drive path or configuration was changed.

`rehearse_neutral_cues.py` completed once with servo supply physically OFF:
3 s blue, 10 s green, 20 s amber, then red. It sends **only** safe-boot HELLO,
LED info/colours and read-only masks/state; no relay, servo enable, stage or
target commands, including cleanup. 1,426 samples kept rail at 0.057..0.069 V,
0 A, all masks disabled. Final read-only 18 disabled, 0 A, 0.063 V.
Operator: **“Yes—colours and countdown clear.”** No physical lowering cue
was authorised during this rehearsal; loaded stance remains unqualified.

Tests: native firmware 3/3 CTests, selected bridge 7/7, server protocol
metadata 1/1, Release USB build; native Pi neutral 28/28 and cue 7/7 tests.
Tests cover nonblocking fragmented/EOF input, premature/missing confirmation,
interactive frontend/capture, LED ACK faults, absent firmware contract,
fault-red override/non-red rejection, no watchdog refresh and the rehearsal
command whitelist. Actual watchdog-red under powered load was not tested.

Raw [rehearsal capture](testing-baselines/hardware/neutral-led-rehearsal-2026-10-10-01.json)
SHA256 `eb99fad1bd4d22f30b56018d14cfdc2c5365914385b598b6185f06678eed7349`
is retained unchanged. Separate [installation/rehearsal record](testing-baselines/hardware/neutral-local-cues-record-2026-10-10.json)
includes backup/tool hashes and operator observations. Staged tools:
`/tmp/hexapod-local-cues.w52uwv/hexapod-pi-bridge/`.

Decision: keep the local cue path and LED-only result. Next is a separately
approved short caught transfer **only with direct interactive operator
console/control available**. If that is impractical, defer or provide another
tested local confirmation interface; do not route `raised` through chat.
No automatic powered test, gait, threshold change or loaded qualification.

#### Local-cued caught transfer #02 — weight support observed; confirmation incomplete, 2026-10-10

The operator ran the installed routine directly in the Pi SSH console.
All 18 zero-angle stages settled; the lower window began at 9.717 s and
the raise cue at 19.725 s. No complete `raised` line reached the tool before
the 30 s transfer deadline. The subsequent shell `raised` command was too
late. The routine stopped with `bench_neutral_stopped` and confirmed its
relay-open / all-output-disabled shutdown. No recorded current or voltage
limit trip occurred. No independent post-reset rail readback was made for
this attempt.

The operator subsequently confirmed the robot is supported and reported:
**“it did appear to hold weight as expected, motors had some give (could be
back driven) but appears to be an expected/acceptable amount.”** This is a
first qualitative weight-support observation, separate from the incomplete
confirmation sequence. Compliance was operator-judged acceptable, not
measured or established as a servo specification. Actual angles, body-height
sag, support forces and the exact loaded interval were not measured.

Sampled aggregate peak was **0.752 A**, powered minimum **5.037 V**, within
the unchanged 3 A / 4.5..5.5 V checks. The 29.989 s hold-window mean was
**0.438 A** (2,099 samples; maximum gap 16.02 ms). That window mixes lowering,
weight support, raising and external support; it is **not** a steady loaded
current measurement. Sampled peaks can miss faster excursions.

Raw [capture](testing-baselines/hardware/neutral-weight-transfer-2026-10-10-02.json),
SHA256 `e27e8c50b572727c35d227e6ed7d2405d87ecaf7dc8528d0ae629cd9374de24c`,
remains unchanged and censored. Separate
[analysis](testing-baselines/hardware/neutral-weight-transfer-analysis-2026-10-10-02.json)
and [operator record](testing-baselines/hardware/neutral-weight-transfer-record-2026-10-10-02.json)
retain both the shutdown status and the useful observation.

Decision: retain the encouraging bounded weight-support evidence, but do
not mark the guided sequence, continuous loaded stance or gait qualified.
Next proposed software improvement is a clearer local confirmation prompt
and tested single-Enter acknowledgement during the raise phase, without
changing deadlines or accepting premature confirmation. It is not yet
implemented. No automatic repeat or powered posture change.

#### Mounted sensors / untethered setup — operator update, 2026-10-10

The operator reports the IMU and MTF-02P optical-flow/ranger are now mounted
and clarified that both external cables and the mechanical tether are
removed, while the robot remains supported. This is a setup update, not a
sensor qualification or authorisation for another powered trial. Current
servo-power state still needs confirmation before a new powered test.

Next proposed sensor batch is non-actuating: record sensor-to-body axes and
offsets, capture stationary IMU data and downward range/flow at the intended
height, then assess range validity, floor-texture dependence, timing and
source freshness. No sensor authority, drive service, firmware, target or
electrical limit was changed by this update. Lost communications can still
remove torque; mechanical fall protection is separate from wireless access.

#### Optical-height centring attempt — undervoltage stop at R31, 2026-10-10

The operator requested zero centring to measure the mounted optical-window
height and confirmed supported robot, clear joints, 5.2 V supply and cutoff
readiness. One supported all-18 sequential run, requested final hold 10 s,
unchanged immediate 3 A stop / 4.5..5.5 V envelope. No weight transfer or gait.
The operator reports joints retain pose after torque removal when supported.

Pi had rebooted and temporary tools were absent. Both drive services were
inactive; restored the same reviewed neutral script (SHA256
`b784678a0e5a966fbfb9e007c09f2cd119bbc61402757a249929c28f155fba01`).
Read-only preflight: 18 disabled, 0 A, 0.0689 V. No firmware flash or reset.

Stages 1..5 settled. Stage 6 enabled R31/index 0 at about 3.080 s; voltage
then fell to **4.4077 V** at sampled current **1.624 A**, triggering shutdown.
Stage-6 sampled peak was **2.406 A**, below the current threshold. The
routine returned `bench_neutral_stopped`, `shutdown_confirmed=true` (relay
open / all outputs disabled). No independent post-reset rail check. All-18
centred pose and 10 s final hold were **not reached**; no automatic retry.
This pose cannot establish the requested neutral optical-window height.

Raw [capture](testing-baselines/hardware/neutral-optical-height-2026-10-10-01.json)
SHA256 `55f1d95be9f92deeab94354f90c2bd6b33a673c622a0ba40568aae55022336ad`
is preserved unchanged. Separate
[analysis](testing-baselines/hardware/neutral-optical-height-analysis-2026-10-10-01.json)
retains the censored status. Stop is an observed supply-envelope failure,
not evidence by itself of a weak battery, regulator defect, snag or ADC
artifact. Request operator observations of R31 clearance/strain and inspect
power conditions before any separately approved repeat. Do not relax voltage
checks to complete centring.

Operator follow-up: **“All looks fine”**; a leg may have rested on the support
and faced extra resistance. This is a plausible explanation, not a confirmed
cause or permission to relax the undervoltage stop. No repeat was performed.
Operator measurements: clarified **35 mm foot-to-floor clearance**, optical
window approximately **130 mm above ground**. Retain 130 mm as a reference
for this observed pose. Measurement uncertainty and true all-joint-zero pose
remain unverified. Lowering the whole robot 35 mm without changing pose
would put the optical window at an estimated 95 mm, not establish a calibrated
sensor-to-body offset or a measured loaded standing height. No lowering is
authorised by this geometric estimate. A non-actuating range/flow capture can use this
reference without another servo-centering attempt.
