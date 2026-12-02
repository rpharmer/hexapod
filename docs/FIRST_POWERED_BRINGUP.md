# First powered hexapod bring-up

**Physical work deferred (2026-12-02).** The current locomotion campaign
uses simulation and host-side tests. This record preserves earlier tests
and the steps for a separately approved restart.

Status: **supported single-joint L33/R33 trials, a near-centred pair hold and
one bounded paired ~7° move/return, plus supported sequential centring of
all 18 joints and a 1 s neutral hold completed; simultaneous startup,
loaded stance and floor gait not yet qualified**. Each powered trial requires its own
review; earlier authorisation is not continuing permission. This procedure
is for the Pi 5 → USB Servo 2040 build, not the optional ESP32 UART bridge.
Keep the robot mechanically supported until a separately reviewed floor test.
The low rail-off ADC excursion is not a gate in this procedure; ordinary
power-distribution and emergency-stop checks still are.

## What is already known

- The replacement Servo 2040 boots with all 18 outputs disabled. Rail-off
  protocol, contact-switch wiring (R3, L3, R2, L2, R1, L1), and read-only Pi
  access passed. The switches have **not** been qualified under leg load.
- The 18 returned joint angles are command echoes, not measured positions.
  Never infer the starting horn or leg angle from the state packet.
- The opt-in async drive currently calls `enable.fill(1)` after its first
  accepted target in `hexapod-pi-bridge/src/main.cpp`. It arms **all 18**
  outputs. It does not send a `SET_POWER_RELAY` command. Do not use it for a
  one-servo powered experiment or assume it controls the physical rail. The
  production drive unit is not installed and must not be started as part of
  preparation.
- The opt-in Pico target watchdog disables outputs and drives its relay-control
  output low after 250 ms without a complete target, then latches a fault
  requiring reset. Relay-open/output-off behavior has been checked during
  supported bench trials; it is not a substitute for the independent cutoff.
  Legacy host-liveness behavior has a different, 2 s deadline. Neither is a
  substitute for the independent physical cutoff; torque-off can cause a fall.
- On 2026-10-10 the operator reported the IMU and MTF-02P optical-flow/ranger
  mounted on the robot. The operator clarified that both external cables and
  the mechanical tether are removed, but the robot remains supported.
  Current servo-power state has not been reconfirmed for a new test.
  Mounting orientation, lever arms, ranger ground clearance, timing and
  measurement quality remain unqualified. Physical mounting alone does not
  enable feedback or establish floor-gait readiness.
  Operator-reported IMU markings: +X rearward, +Y rightward, Z circled dot;
  marked face confirmed upward. Candidate sensor-to-body rotation is
  180 degrees about body Z; decoded axis responses still need verification.
  MTF-02P points downward with the central view clear; peripheral obstruction
  remains possible. Wires exit left, two-lens unit is forward, one-lens unit
  rearward, and mounting is roughly level with the chassis top. Flow signs
  remain unqualified; optical-window height comparisons are recorded below,
  but the absolute datum/offset remains unresolved. See the
  [mounted-sensor record](HARDWARE_IMU_CAMPAIGN.md#mounted-sensor-setup--operator-report-2026-10-10).

## Gate A — software and configuration, with motor rail physically off

Latest sensor-only comparison (2026-10-11): with white paper beneath the
mounted MTF-02P and the operator's unchanged 130 mm reference, its reported
range median is **88 mm**, versus 108 mm on carpet in the previous day's
captures. Raw-byte audit agrees with the saved readings. No correction,
calibration, servo or relay command was applied. IMU/Pico USB devices were
not currently enumerated, so the new capture is MTF-only and does not
establish current actuator state. The operator subsequently disclosed the
ranger had been removed/replaced with a possible orientation change, so
the 20 mm change cannot be assigned to surface alone. The current target
is wood with slight sheen; its window-to-target height and mounting need
confirmation before comparing another capture. See the
[white-paper comparison](HARDWARE_IMU_CAMPAIGN.md#white-paper-stationary-range-comparison--2026-10-11).
Sensor control authority and floor-gait readiness remain unqualified.

Later on 2026-10-11 the operator confirmed the wooden-target setup remains
130 mm from the optical window, with the robot supported and sensor fixed
pointing down. The subsequent 30 s MTF-only capture reports **92 mm median
(91..93 mm)**, with a clean stream and matching raw payloads. This is the
new fixed-mount diagnostic baseline, not a surface-effect conclusion or a
calibration. No actuator command or setting changed. See the
[wood baseline](HARDWARE_IMU_CAMPAIGN.md#fixed-mount-wood-baseline--2026-10-11).

Following an operator-reported Pi/Pico restart and +31 mm lift, a new
sensor-only capture reported **125 mm median (124..126 mm)** at derived
161 mm reference height. The +33 mm reported change is close to the +31 mm
physical step, while the absolute discrepancy remains -36 mm. This supports
an offset/datum investigation but is not a calibrated correction (two points
and restart confounding). USB devices remain unenumerated; no motor/relay
command or control enable occurred. See the
[distance-step record](HARDWARE_IMU_CAMPAIGN.md#wood-distance-step-check-31-mm-and-restart--2026-10-11).

Return to the original height later the same session produced **95 mm
median (93..96 mm)** at the operator's 130 mm reference. The ranger's -30 mm
change is close to the reported -31 mm lowering, but the baseline is 3 mm
above its previous 92 mm. This strengthens a roughly 35..38 mm offset/datum
candidate without qualifying calibration or control. No further restart
reported; 19 startup/unframed bytes were discarded before healthy decoded
samples. No actuator command/settings write occurred. See the
[return-height record](HARDWARE_IMU_CAMPAIGN.md#wood-return-to-height-repeat--2026-10-11).

Third distinct wood height **185 mm** returned **150 mm median (149..151)**,
exactly +55 mm versus the latest 130 mm/95 mm setup. Three post-restart
reference heights show 35..36 mm shortfall with approximately unit local
gain. This is a diagnostic offset/datum candidate, not a production
correction or control qualification. Capture was receive-only; no actuator
or sensor-setting commands. See the
[185 mm record](HARDWARE_IMU_CAMPAIGN.md#third-distinct-wood-height-185-mm--2026-10-11).

Settings/identity audit subsequently read firmware **1.1.0**, AUTO protocol,
50 Hz range setting and optical-flow scale 1.0. No range-offset field is
exposed by the reviewed vendor schema. The read-only-in-command-semantics
heartbeat caused AUTO to negotiate **MicoLink instead of MSP**; a subsequent
30 s passive raw replay confirms 1,431 MicoLink packets at the same 150 mm
median. Use the MicoLink decoder for the current stream; do not silently
change device settings to restore MSP. No SET/calibration/reset/actuator
commands occurred. This narrows the shortfall investigation but does not
establish its cause or enable sensor feedback. See the
[settings and AUTO record](HARDWARE_IMU_CAMPAIGN.md#mtf-02-settingsidentity-read-and-auto-negotiation--2026-10-11).

Later raised-target check: operator added a ~73 mm block under the unchanged
185 mm-height setup (height/position confirmation pending), giving a derived
~112 mm window distance. A new receive-only MicoLink capture reports **64 mm
median (63..66 mm)**. The previous offline +35 mm candidate gives 99 mm,
13 mm short of that derived reference; it is not established as a universal
correction. Approximate geometry and unknown block surface remain confounders.
Operator subsequently identified **blue paper** on the block and directly
measured about **110 mm** clearance: the raw shortfall is therefore ~46 mm,
and the unchanged +35 mm offline candidate remains ~11 mm short. The initial
derived 112 mm comparison is retained for provenance. A same-height target
swap can distinguish surface effects without further raising the robot.
No calibration/setting/actuator commands or control promotion. See the
[block check](HARDWARE_IMU_CAMPAIGN.md#raised-targetblock-held-out-range-check--2026-10-11).

Operator then removed the block, retaining blue paper at the original target
plane. At the carried-forward ~185 mm height, the new 30 s passive capture
reports **144 mm median (142..145)** versus prior wood150: ~41 mm shortfall,
6 mm lower than wood. Same blue paper at ~110 mm previously read64, so the
~75 mm distance change produces80 mm change. This suggests modest additional
target/session/distance effects, not a validated universal correction. A
same-height white-paper comparison is next; no further robot lift is needed.
No motor/settings commands or sensor authority change. See the
[blue-paper comparison](HARDWARE_IMU_CAMPAIGN.md#blue-paper-without-block-same-height-surface-comparison--2026-10-11).

Same-plane white-paper capture then reports **148 mm median (147..149)** at
the carried-forward ~185 mm distance: 4 mm above blue144, still ~37 mm short.
The original +35 mm offline candidate gives183 (~2 mm residual) without
retuning. This narrows the target/session contribution but does not establish
the cause or universal correction. White on the same block at ~110 mm is
the remaining focused comparison; no further robot raising. Six MTF suites
pass, no motor/settings commands or sensor control promotion. See the
[white-paper comparison](HARDWARE_IMU_CAMPAIGN.md#white-paper-without-block-blue-to-white-comparison--2026-10-11).

Final white-paper/block capture reports **67 mm median (66..69)** against
the carried-forward ~110 mm clearance, ~43 mm short. Completed grid:
blue185/144, white185/148, blue110/64, white110/67. White-vs-blue is only3–4 mm;
the much larger baseline under-reading remains. Stop repeated surface swaps
and do not raise the robot further; next is vendor calibration guidance or an
explicit shadow-only correction design, not silent use of +35 mm in control.
No settings/motor commands or feedback promotion; six MTF suites pass. See
the [completed comparison](HARDWARE_IMU_CAMPAIGN.md#white-paper-on-block--completed-nearfar-surface-comparison-2026-10-11).

1. Record the repository revision **and dirty-tree state**, Pico firmware
   revision/hash, Pi bridge binary hash, server binary hash, board revision,
   battery/regulator model, wiring revision and physical support arrangement.
   Do not flash or deploy a new drive service merely to establish this record.
2. Run `scripts/verify.sh` with the Pinocchio environment and real-physics
   simulator path. Resolve failures or record the precise failing gate before
   any powered trial. Host tests do not qualify a physical power path.
3. With the rail cutoff physically off, repeat the read-only Pico preflight:
   safe-boot capability present, 18 outputs disabled, finite state and low
   reported rail voltage. Verify the Pi diagnostics service is inactive and
   no actuation-capable service is installed or auto-starting.
4. For later Wi-Fi work, measure a fresh WSL↔Pi clock bound, verify DNS, the
   pinned DHCP firewall address, certificate validity, one-use ownership,
   applied-target age and stale-lease rejection. A past clock measurement is
   not a current-session pass. Direct USB remains the first powered link.
5. Implement and host-test a **separate, explicitly manual bench path** that
   can enable exactly one chosen servo while the other 17 remain disabled,
   bounds target displacement and duration, requires fresh arming, and fails
   closed on link loss or expiry. Verify its actual Pico enable-bit readback.
   The current all-18 async-drive path is not this bench path.

### Non-actuating preflight record — 2026-10-07

The software check ran at `bee95cd` with a dirty worktree (including the
deployment and sensor work in progress); it is not a clean release artifact.
From the repository root, with the Pinocchio dependency environment and the
real physics-simulator executable selected, `scripts/verify.sh` passed:
117/117 server tests, 3/3 Servo 2040 host tests, 1/1 ESP host test, 24/24
Pi-bridge tests, and scenario smoke. The 24 Pi tests include the new ADC-mux
read-only probe's host safety test. No physical actuator was used by that run.

In the same session, Pi diagnostics service was `static`/inactive, no drive
unit was installed, the dedicated firewall unit was active, and TCP 9872 had
no listener. The control host still held the allowlisted `192.168.1.15`; the
robot DNS name resolved to `192.168.1.21`. Windows, WSL and Pi time services
reported healthy. A 100-sample WSL↔Pi bench clock probe bounded Pi-minus-WSL
to 0.278–2.399 ms in its best interval (RTT median 2.568 ms, max 5.129 ms).
That is a current-session observation, not a sustained/interference pass.
The read-only Pico preflight reported safe boot, 18 disabled outputs,
0.063 V rail and zero current. It did not close the relay or send a target.

**Gate A remained open at this point:** the isolated single-servo bench path
existed in source and passed host tests, but had not yet been flashed or
rail-off tested on the replacement board. See the 2026-10-08 flash record
below. Full software verification does not close Gates B or C.

### Isolated bench software — later flashed, not motion-qualified

The bench-only Pico HELLO capability requires its 250 ms target watchdog and
locks the first selected output for the session. All-joint target upload and
other output-enabling commands are blocked in this mode. The Pi-side
`hexapod-pi-bridge/tools/bench_single_servo_supported.py` defaults to a
plan-only printout; execution requires explicit flags, an observed start
angle, a reviewed current limit, and an operator at the physical cutoff.
It limits the excursion to 0.035 rad and checks the 17 disabled outputs and
4.5–5.5 V rail throughout. A software error attempts relay-off and all-output
disable; a lost USB link relies on the Pico watchdog, so the physical cutoff
is still mandatory. No firmware flash or powered servo command was made in
this earlier software batch; the later flash is recorded below.

The software review also found that the server sends radians while the Pico's
pulse calibration had used raw `-45`/`+45` values. The source now maps the
same ±45° endpoints as **±0.7854 rad** and host-tests that unit contract.
This changes the effective PWM movement per commanded radian substantially;
the new firmware must not be treated as equivalent to the previously flashed
build. Inspect the selected joint's actual horn angle and stops before any
powered bench command. The correction has since been flashed but remains
unqualified for powered movement.

The final software run of `scripts/verify.sh` passed: 117/117 server tests,
3/3 Pico host tests, 1/1 ESP host test, 26/26 Pi bridge tests, and scenario
smoke. The Pico cross-build also produced an ELF/UF2 image. None of these
software results closes the physical-power or first-motion gates.

### Relay-only supported observation — 2026-10-07

The operator confirmed the robot supported, measured about 5 V at the
regulator output **upstream** of the relay, and confirmed a reachable physical
cutoff. With that cutoff on, the Pico still read only 0.063 V downstream,
0 A, and 18 disabled outputs. A separately approved 200 ms relay-only pulse
sent no targets or servo-enable commands. The operator heard a relay click
and reported no movement or other unusual effect. The test sent relay-open and
received its ACK, but a rail read about 100 ms later was still above 0.5 V;
the tool conservatively stopped and the operator switched the physical cutoff
off. Its output did not retain the exact pulse or post-open voltage, so this
attempt does **not** prove the rail reached 5 V or establish a discharge time.

After the operator switched the cutoff back on, a read-only check (no relay
command) reported 0.066 V, 0 A and 18 disabled outputs. That supports the
relay being open after the pulse. Residual rail capacitance is a plausible
explanation for the 100 ms reading, not a proven one. No servo was armed. Do
not repeat the pulse to chase the discharge curve; Gate C still requires the
single-servo bench path and physical supply/stop review.

### Voltage-scaling audit and relay-only remesure — 2026-10-08

The firmware selects Pimoroni's voltage-sense mux channel and uses its
`VOLTAGE_GAIN = 3.9 / 13.9` divider factor. The ADC conversion divides the
measured pin voltage by that factor; the full-state packet places voltage
after 18 float joint echoes and six contact bytes (offset 78). These agree
with Pimoroni's Servo 2040 library and schematic. A near-zero reading with
the relay disconnected is the **downstream servo rail**, not the powered
regulator output. It does not show that the battery is flat.

With the battery/regulator powered, robot supported, operator at the
independent cutoff, and all 18 outputs confirmed disabled, the same 200 ms
relay-only check measured **5.226 V and 0.0435 A while connected**. It sent no
targets or servo-enable command. The operator also reported an independent
**5.2 V multimeter reading at the Servo 2040 EXT terminals**, consistent with
the onboard reading (the exact switch state and timestamp of the meter reading
were not logged). The relay-disconnect command was acknowledged. The reported
voltage was 1.166 V after 100 ms, then 0.313 V on a later read-only check and
0.141 V five seconds after that. Both later checks showed
zero current and 18 disabled outputs. This declining voltage supports rail
capacitance discharging, but the ADC alone does not establish the actual relay
contact state. The probe still marks the 100 ms post-disconnect check as
stopped, not passed. A subsequent read-only check returned 0.060 V, 0 A and
18 disabled outputs. The operator then removed battery power with the
physical cutoff and reported no movement, unusual sound, heat or smell. Do not
use this observation to enable servos or skip Gate B/C.

### Replacement-board rail-off flash and readback — 2026-10-08

The operator freshly confirmed the physical servo-power cutoff was removing
power and the robot was secure. On the Pi, both bridge services were inactive,
the drive unit was not installed, no process held the Pico serial port, and
the replacement board appeared as
`usb-Raspberry_Pi_Pico_E66598541B622B33-if00`. The current 2 MiB flash was
backed up to `/home/volly/pico/servo2040-preflash-20261008.bin` (SHA-256
`c9e102469ba0d9a10e8f0334fd364c98226925120c032aa11e336dbf6b11fde8`).

OpenOCD programmed the Release USB-only `hexapod-client.elf` from dirty tree
`bee95cd` and reported **Verified OK** before resetting the Pico. The staged
ELF SHA-256 was
`b449f3ee1538cda5a3323920250a31cc8830cf99a1409bb3c6249e2cf029199b`.
The read-only preflight then reported protocol 4, all 18 outputs disabled,
0 A, and 0.060 V on the disconnected rail. A second HELLO requested the
watchdog, safe-boot, and isolated-bench capabilities; all three were granted
(`capabilities=14`), with all 18 outputs still disabled, 0 A, and 0.063 V.
No target, servo enable, or relay command was sent. The Pico was reset after
that capability check, and the ordinary safe-boot readback again showed all
18 outputs disabled and 0.063 V. Both bridge services remained inactive.

This closes the **flash and rail-off readback** item only. No servo motion,
loaded contact, relay operation with this firmware, watchdog timing, or
physical safe-state behavior under power was qualified. Gates B and C remain
open; do not use the all-18 async drive path for first movement.

### First-joint preparation — no PWM or relay command

For L33 (index 5), the Pi-side bench tool now has a tested `--hold-only` mode.
It can command just one inspected angle for a 100–500 ms hold, with no
deliberate second-angle step; an initial jump remains possible because the
firmware has no physical angle feedback. The operator reported that L33 has
clearance either side and appears near its midpoint, and that the replacement
board's USB/external-power trace is cut. The regulator is powered at the
physical cutoff, but the relay is open. A fresh read-only Pico preflight
showed 18 outputs disabled, 0 A and 0.060 V on the downstream rail; both Pi
bridge services were inactive. The Pi-side hold-only plan printed without
opening the serial port. No powered PWM or relay command has been run in this
preparation batch.

### New-firmware relay-only pulse — stopped, 2026-10-08

With the operator's go-ahead for the supported, 5.2 V, cutoff-attended
relay-only check, the new-firmware Pico preflight again showed all 18 outputs
disabled, 0 A and 0.057 V downstream. The 200 ms relay pulse sent no target
or servo-enable command. During the pulse it read **5.200 V, 0.071 A**. The
relay-open command was acknowledged, and repeated reads continued to show
all 18 outputs disabled and 0 A. After two seconds the rail still read
**0.675 V**, above the probe's 0.5 V discharge threshold. The probe stopped
and requested the independent physical cutoff. Capacitor discharge versus a
relay/contact fault remained undetermined from this sample. The operator
then switched the physical cutoff off and reported no movement, unusual
sound, heat or smell. A subsequent read-only Pico check showed 18 outputs
disabled, 0 A and 0.066 V downstream. A cutoff-on, read-only check is still
needed to distinguish a slow discharge from a relay contact stuck closed.

With the physical cutoff re-enabled but no new relay command, read-only Pico
voltage remained 0.063 V, 0 A, with all 18 outputs disabled. This supports a
slow discharge and a relay that reopened; it is not an independent contact
continuity measurement.

The first explicitly approved L33/index-5 hold-only attempt then stopped on
its first post-relay-close read: **0.060 V, 0 A**, below the expected powered
envelope. It sent the bench target of 0 rad to only L33, received the
relay-close ACK, then the low-voltage reading caused its cleanup to send
relay-open and all-output-disable. No deliberate second-angle step was sent.
The operator switched the independent cutoff off and reported no movement or
unusual sound. The Pico then rejected a read-only HELLO, consistent with the
expected watchdog fault latch after a bench target expires. With the cutoff
off, an OpenOCD reset restored normal safe boot; readback showed all 18
outputs disabled, 0 A and 0.063 V. A race between relay ACK and physical
closure is a plausible cause of the initial low-voltage sample because the
relay-only pulse reached 5.200 V after 200 ms, but it is not proven. The
Pi-side bench tool now polls voltage, current and output isolation for at
most 100 ms after the relay ACK instead of rejecting the first low sample;
host tests cover delayed rail rise and a rail that never rises. That changed
tool has not been rerun on the powered robot. A repeat requires fresh
operator approval and cutoff readiness.

### L33 hold-only retry — current stop, 2026-10-08

After fresh approval and a safe preflight (18 disabled outputs, 0 A,
0.066 V downstream), the Pi ran the updated 100 ms relay-startup polling
path for L33/index 5 at commanded 0 rad, with no deliberate angle step. The
powered rail did rise, but the first powered sample was **4.821 V, 1.799 A**.
This exceeded the predeclared **1.0 A sampled-current stop threshold**. The
tool aborted and attempted relay-open plus all-output-disable. This is not
evidence that the joint reached 0 rad or that 1.799 A is an acceptable steady
load; the sample could include start-up current or a large position error.
The operator was instructed to use the physical cutoff and report movement
and any abnormal sound, heat or smell. The operator reported no visible
movement; L33 appeared already close to the commanded angle. After the stop,
the operator moved that joint a small amount by hand and reported it moved
easily and freely, without a hard stop. The physical cutoff is now off. With
the cutoff off, an OpenOCD reset cleared the expected watchdog latch and a
read-only preflight showed 18 outputs disabled, 0 A, 0.060 V; both bridge
services were inactive. A free joint makes a mechanical stop less likely,
but does not distinguish start-up current from servo position error, load,
or wiring/supply impedance. Do not raise the threshold or retry solely on
this observation. No whole-body target or gait command was sent.

**Next diagnostic:** isolate servo electrical/start-up demand from linkage
load and unknown horn zero before another powered trial. Prefer an unloaded
L33 servo or a separate spare servo on the same output, with the robot still
supported and the independent cutoff attended; record actual servo model,
calibration pulse range, wiring and current-limited supply arrangement first.
Keep the 1 A software stop and do not infer a measured servo angle from the
command echo. A different current limit or loaded retry needs its own
reviewed physical envelope and explicit approval.

### L33 hold-only repeat after clearing possible snag — 2026-10-08

The operator reported L33 now free either side and near midpoint, robot
supported, and cutoff attended. With the physical cutoff on, the read-only
preflight showed 18 disabled outputs, 0 A and 0.060 V downstream. The same
L33/index-5 0 rad, 100 ms hold-only command with the unchanged 1 A stop limit
then **completed**. The rail rose after two startup samples (consistent with
the previous immediate-read race). During three powered hold samples voltage
was 5.192–5.223 V and peak sampled current was **0.047 A**. Exactly one PWM
channel was enabled during the hold; the tool reopened the relay and read
all 18 outputs disabled afterward. No angle step or whole-body target was
sent. The operator then switched the physical cutoff off and reported only a
small expected L33 movement, with no unusual signs reported. After resetting
the Pico to clear the expected watchdog latch, the final read-only preflight
passed: all 18 outputs disabled, 0 A, and 0.060 V downstream; both Pi bridge
services remained inactive. This qualifies only a brief supported L33
midpoint hold, not the direction, travel, torque-off behavior, other joints,
or walking.

### L33 small-angle attempt — cutoff-state mismatch, 2026-10-08

The operator authorized one L33/index-5 +0.02 rad step and return from the
previous 0 rad hold, with 100 ms per phase and the unchanged 1 A sampled-current
stop. The read-only preflight showed 18 disabled outputs, 0 A, and 0.066 V.
After the relay ACK, all 11 startup samples over approximately 100 ms stayed
at 0.060–0.069 V and 0 A. The tool stopped before the step phase and sent
relay-open plus all-output-disable. The operator subsequently clarified that
the physical cutoff had in fact been OFF during this attempt, explaining the
missing rail voltage. No powered angle change was tested. A subsequent
read-only Pico request was rejected, consistent with the expected target
watchdog latch. The operator then authorized a controlled reset with the
regulator powered and the independent cutoff attended. Readback confirmed
all 18 outputs disabled, 0 A and 0.069 V downstream before the retry. Do not
infer a servo or relay fault from this zero-voltage attempt.

### L33 small-angle powered retry — current stop, 2026-10-08

With the supported robot and powered regulator, the same one-step/return
trial stopped at **1.779 A and 4.815 V**, exceeding the unchanged 1 A sampled
stop threshold. The tool sent relay-open and all-output-disable; its shutdown
readback did not raise an error. The old log did not identify the phase of
this sample, so whether the +0.02 rad target was acknowledged is unknown.
The operator reported no unusual signs and requested using the verified relay
for routine power control, retaining the physical cutoff as the emergency
stop. After a controlled reset with the cutoff closed, final readback showed
all 18 outputs disabled, 0 A and **0.063 V** downstream; both bridge services
were inactive. A subsequent diagnostic used only the starting-angle hold,
as recorded below.

The bench tool now retains each startup/hold/step/return sample with phase,
command angle and elapsed time, including the rejected sample. JSON reports
whether the angle step was acknowledged and shutdown was confirmed. Reported
peak current now includes startup samples, which the previous success summary
excluded. Tests cover current stops before and after the step, successful
startup peak accounting, and relay/output cleanup; power limits are unchanged.
All 11 bench-tool tests pass on WSL and the Pi. The improved tool is staged
on the Pi; its first powered diagnostic is recorded below.

### L33 instrumented hold — delayed current rise, 2026-10-08

One 100 ms hold-only diagnostic at the unchanged 0 rad target captured a
current stop without sending a nonzero angle step. The rail reached 5.203 V
at elapsed 23 ms with 0.0007 A, then measured 5.215 V / 0.071 A at 27 ms and
5.215 V / 0.0007 A at 71 ms. At 115 ms the sample was **4.724 V / 2.087 A**,
and the tool stopped with `shutdown_confirmed=true` and
`angle_step_acknowledged=false`. Thus the overload sample occurred about
92 ms after the first powered rail reading, during the starting-angle hold.
The small commanded step is not required to reproduce it. The operator saw
no clear movement, or only a small amount.

After reset, with the regulator still powered upstream, final readback showed
all 18 outputs disabled, 0 A and **0.118 V** downstream; both bridge services
remained inactive. The verified relay is the routine power-control boundary;
the independent physical cutoff remains available for emergency or unconfirmed
shutdown. No further powered trial followed this capture. Raw timings and
readings are retained in
`testing-baselines/hardware/l33-hold-current-stop-2026-10-08.json`.

Firmware inspection confirms index 5 uses 958/1988 microsecond endpoints at
minus/plus 45 degrees: 0 rad corresponds to 1473 microseconds, and +0.02 rad
would add approximately 13.1 microseconds. No obvious large pulse conversion
step was found. These commands and echoes do not establish the actual horn
angle. The delayed sampled current and voltage drop still require separating
servo/linkage demand from supply or measurement effects; they do not establish
a stall or rule out a measurement transient. The next useful physical diagnostic
is an unloaded-servo/current comparison or independent current/voltage capture,
with the existing limits retained. Direction/travel qualification remains open.

### Unloaded spare on L33 output — 2026-10-08

The operator replaced the L33 connection with an unmounted spare of the same
model, reported healthy on a servo tester immediately before the trial. Its
shaft was not visible and its initial angle was not established. With all 18
outputs initially disabled, the same 0 rad / 100 ms hold-only diagnostic
stopped at **1.748 A and 4.844 V**, at elapsed 115 ms. The rail had reached
5.220 V / 0.079 A at 23 ms. Shutdown was confirmed and no angle step was sent.
This reproduces the high-current sample without the robot's L33 linkage;
it does not rule out normal motor demand to reach the starting angle.

A 200 ms relay-only comparison with all PWM outputs disabled measured
5.197 V / 0.008 A at its endpoint. The relay-only tool was then improved to
record samples throughout the pulse and stop on an early current or
overvoltage excursion, retaining its existing 0.5 A limit, 100–300 ms pulse
range and two-second discharge check. All eight relay-tool tests passed on
WSL and Pi, including early-current detection and delayed voltage startup.
The existing 11 servo-tool tests also passed on WSL.

One timed relay-only capture took 17 readings at roughly 13 ms intervals over
203 ms. Powered samples were **5.197–5.235 V** and peak sampled current was
**0.098 A**, including the 90–120 ms interval. No output was enabled. Both
relay-only comparisons missed the unchanged post-open discharge gate:
0.678 V remained at the end of the two-second observation. Subsequent
read-only checks passed below 0.5 V; the final check was **0.244 V / 0 A**
with all 18 outputs disabled and both bridge services inactive. The continuing
decay supports residual charge, but the full relay-only test remains scored
as stopped and its gate was not loosened.

Raw holds and timed baseline samples are retained in
`testing-baselines/hardware/l33-unloaded-spare-2026-10-08.json`. The experiment
narrows the next investigation to initial centering demand, delivered PWM or
command-associated measurement effects. Firmware inspection found the relay
on GPIO 26, distinct from ADC multiplexer address pins 22/24/25, and the servo
driver configured for 50 Hz; repeated target writes do not explicitly reset
the PIO clock. Actual output waveform is still unmeasured. Establish the spare's
starting position and visibility, or capture PWM width/period with the rail
open, before interpreting the sampled peak as a persistent servo fault.

### Unloaded spare settling capture — 2026-10-08

At the operator's request, one longer hold tested whether the current peak
settles. The spare remained unmounted on L33/index 5. The explicit test-local
envelope was a 500 ms hold at 0 rad, 3 A absolute sampled-current stop, and
at most 100 ms of consecutive observed current above the normal 1 A limit;
voltage remained bounded to 4.5–5.5 V. No angle step was sent. Target refresh,
single-output isolation and shutdown remained active. Requested sampling delay
was 10 ms, giving about 14 ms between readings including serial transactions.
The original immediate-stop defaults and installed-servo trial limits were
not changed. `--confirm-servo-unloaded` explicitly recorded the free-spare
setup rather than claiming its shaft angle had been observed.

The hold **completed**, with two startup samples and 36 hold samples. Current
peaked at **1.561 A / 4.879 V** at elapsed 125 ms, measured **1.118 A** at
139 ms, then **0.818 A** at 153 ms. It fell to **0.106 A** at 293 ms and
**0.079 A** at 307 ms. Subsequent readings were mostly 0.05–0.10 A, with one
0.160 A sample. The voltage recovered to about 5.23 V. Thus the earlier
immediate 1 A stop did censor a settling transient on this spare; the current
is not persistently high during the longer capture. This supports startup or
initial-centering demand, while actual shaft motion and loaded L33 behavior
remain unverified.

The tool confirmed relay-open and all-output-disable. After reset, final
readback was **0.095 V / 0 A**, all 18 outputs disabled, and both bridge
services inactive; regulator power remained upstream of the open relay.
Raw samples and the reviewed current policy are retained in
`testing-baselines/hardware/l33-spare-settling-2026-10-08.json`.
All 16 bench-tool tests pass on WSL and Pi, including brief-peak settling,
sustained-current stop, immediate absolute-limit stop, and explicit unloaded
confirmation. The next loaded-joint trial needs its own transient envelope
and observation; the spare result does not measure the installed joint's
torque, direction or clearance.

### Startup versus warm movement statistics — 2026-10-08

Five scored unloaded-spare attempts produced four complete 500 ms
start/+0.02 rad/return captures and one pre-target USB-session handshake stop.
No stopped attempt was replaced to obtain five successes. Aggregate sampled
peaks were 0.090–0.110 A on repeat power-up, 0.102–0.110 A for the tiny warm
step, and 0.098–0.110 A on return. Minimum powered voltage was 5.192 V.
Unlike the earlier 1.561 A capture, these repeat starts did not reproduce a
large initial positioning event. Actual shaft travel was not visible or
measured; small unloaded commands are not representative loaded gait tests.

See [servo power characterisation campaign](SERVO_POWER_CHARACTERISATION_CAMPAIGN.md)
for statistics, raw captures, setup failures and the next measurement stages.
The aggregate no-PWM baseline averaged 0.064 A; do not multiply this by 18 as
if it were per-servo idle current. All-channel enable remains unqualified.
Final read-only check after reset: all 18 outputs disabled, 0 A, rail 0.075 V;
bridge services inactive. Routine power control used the verified relay;
the regulator-side cutoff remains powered as requested.

### Separate motor-enable capture — 2026-10-08

Installed and verified an opt-in `BENCH_POWERED_BASELINE` capability after
preserving the existing 2 MiB flash. The new bit requires isolated bench mode
and the unchanged 250 ms target watchdog; normal driving is unchanged.
All-off rail readback before/after flashing was 0.063/0.060 V with zero
current. One supervised unloaded-spare trial kept all PWM off for a short
rail-powered baseline, then enabled only index 5, made the same +0.02 rad
step and returned. Peak aggregate current: PWM-off 0.090 A, motor enable
0.098 A, warm step 0.114 A, return 0.110 A. Minimum powered voltage 5.194 V.
This did not reproduce the earlier 1.561 A event; actual shaft movement
remains unverified. It does not qualify simultaneous all-servo enable.

See [campaign batch 1b](SERVO_POWER_CHARACTERISATION_CAMPAIGN.md#batch-1b-separate-rail-power-from-motor-activation--2026-10-08)
for hashes, raw samples, limitations and tests. Final reset/readback verified
all 18 outputs disabled, 0 A and rail 0.069 V; both Pi bridge services inactive.
Routine shutdown used the verified relay; regulator-side cutoff left powered
as requested. No new powered action follows automatically from this pass.

### Installed L33 restored — stopped hold, 2026-10-08

After the operator restored installed L33 in place of the spare and
reconfirmed support/clearance, one 100 ms 0 rad hold stopped at the original
immediate 1 A limit: 1.861 A and 4.798 V at 111 ms elapsed. The operator saw
the joint move towards midpoint. This is an observed physical response,
not a qualified completed hold or evidence of settled installed-load current.
No angle change, transient allowance, automatic retry or other-joint command.
Software shutdown confirmed; final reset/readback: all 18 outputs disabled,
0 A, rail 0.060 V. Details and raw samples are in
[the power campaign](SERVO_POWER_CHARACTERISATION_CAMPAIGN.md#installed-l33-reconnected--2026-10-08).

### Same-limit installed L33 repeat — stopped, 2026-10-08

After near-midpoint/no-strain confirmation and fresh operator approval, one
same 100 ms hold also stopped: 2.071 A and 4.721 V at 111 ms elapsed. No
angle step, higher allowance or additional servo output. Shutdown confirmed;
reset/read-only final state: 18 outputs disabled, 0 A, rail 0.063 V. The repeat
did not reduce the peak and again censored settling. Stop short-test repetition
and clarify observed motion, torque-off drift and the installed load before
planning another powered observation. Raw record is retained in
`testing-baselines/hardware/l33-reconnected-repeat-hold-2026-10-08.json`.

### User-approved longer L33 hold — completed, 2026-10-08

One 1-second hold at 0 rad with a freshly approved immediate 3 A sampled stop
completed. L33 current peaked at 1.312 A at 111 ms, fell below 1 A by 139 ms,
and remained below 0.2 A from 167 ms. Final 100 ms mean: 0.062 A; minimum
powered voltage: 4.925 V. The operator reports it definitely moved and settled
and everything seemed fine. No deliberate angle step, other-joint output,
transient allowance or firmware change. This is a separately approved envelope,
not a pass of the earlier 1 A stop gate. Normal driving defaults are unchanged.

Shutdown confirmed; final reset/readback: 18 outputs disabled, zero current,
rail 0.069 V. See the [campaign](SERVO_POWER_CHARACTERISATION_CAMPAIGN.md)
and `testing-baselines/hardware/l33-installed-settling-2026-10-08.json`.
Angular accuracy, torque-off drift, loaded gait and all-servo enable remain
unqualified. No further powered action is automatic.

### User-approved visible L33 step/return — completed, 2026-10-08

After explicit arc/return clearance and cutoff readiness confirmation, one
0 -> +0.122 -> 0 rad (~7 degrees) sequence completed, 500 ms per phase,
on L33/index 5 only with the reviewed immediate 3 A sampled stop. Added and
flashed the explicitly requested bench-only visible-step capability (bit 5);
normal-drive behavior, ordinary bench bounds and the 250 ms watchdog are
unchanged. No transient allowance or other output enabled.

Sampled initial hold/move/return peaks: 0.110 / 0.693 / 0.608 A; minimum
powered voltage: 5.031 V. Operator confirms positive command lowered the
foot, return raised it to the starting position, nothing unusual observed.
This is visual direction/return evidence, not measured angular calibration.
Shutdown confirmed; final reset/readback: all 18 disabled, 0 A, rail 0.060 V.
Raw/analysis artifacts and firmware hashes are in the
[power campaign](SERVO_POWER_CHARACTERISATION_CAMPAIGN.md). Multi-servo
enabling and loaded gait remain unqualified; no further trial is automatic.

### R33 centring and visible step — completed, 2026-10-08

R33/output 3/index 2 alone was centred at 0 rad for 1000 ms, then, after
operator confirmation, tested with 0 -> +0.122 -> 0 rad at 500 ms per phase.
Retained immediate 3 A sampled stop and 4.5..5.5 V checks. Centring peak/min
voltage: 1.916 A / 4.798 V, then current sampled below 0.2 A from 167 ms.
Step overall peak/min voltage: 0.620 A / 5.065 V. Operator reports normal
movement: positive command raised the foot, returning lowered it back.
Actual angular accuracy remains unmeasured; no calibration/sign change.

Both shutdowns confirmed; final reset/readback after step: all 18 outputs
disabled, 0 A, rail 0.149 V. Step output was truncated: summary retained,
phase-resolved trace unavailable. Do not treat it as a complete statistics
capture or repeat automatically. Full centring trace, analysis and step
summary are linked in the [campaign](SERVO_POWER_CHARACTERISATION_CAMPAIGN.md).
Regulator remains 5.2 V. A paired test needs explicit two-output bench
safeguards and separate approval; current firmware locks to one output.

### Paired bench software — implemented, not flashed, 2026-10-08

Explicit HELLO bit 6 and atomic ten-byte `SET_BENCH_SERVO_PAIR_TARGET` (`0x1C`)
now support exactly two locked outputs. Both members are validated before one
PWM load; ordinary drive paths cannot bypass isolation. Relay-on requires the
complete fresh pair and exact two-output mask. The unchanged 250 ms watchdog
stops both outputs. Old firmware is rejected before targets/relay. Single-servo
and normal-drive behavior are unchanged. Built Release USB firmware locally;
no flash, relay, reset or servo command was sent in this software batch.

New `bench_servo_pair_supported.py` defaults to plan-only, keeps the existing
4.5..5.5 V/maximum 3 A **aggregate** sampled envelope and 100..500 ms phases,
and offers no extended-hold/transient/baseline bypass. Execution requires
four physical confirmations and a new capture file reserved before serial.
Full traces are saved at source before compact output. Analysis identifies
the pair and refuses pooled single/pair comparisons.

Firmware host CTests 3/3, pair-tool tests 13/13 on WSL and Pi, single-tool
tests 33/33 on both, analysis tests 8/8 and eight selected bridge CTests passed;
server protocol-metadata test passed. These are software tests, not a powered
pair qualification. Next obtain separate flash/reset readiness, verify
outputs-off, then approve one 500 ms pair hold before any paired step.
Regulator stays at 5.2 V; retain stop outcomes without automatic reruns.

### First R33+L33 pair hold — completed, 2026-10-08

After fresh support/clearance/5.2 V/cutoff confirmation, preserved the prior
ELF, flashed and verified the pair firmware, then verified all outputs off.
One 500 ms hold at 0 rad on indices 2 and 5 completed with the unchanged
3 A aggregate immediate sampled stop. HELLO granted pair/watchdog/safe-boot
`0x46`; exactly both selected outputs were read enabled, other 16 disabled.
No deliberate angle change, transient allowance or automatic retry.

Sampled peak/mean current: 0.106 / 0.062 A; minimum powered voltage 5.192 V.
Operator reports all looks good. Both starts were already near centred;
this does not qualify large simultaneous initial corrections or loaded gait.
Full trace saved at source before compact output. Shutdown confirmed; final
reset/readback: all 18 disabled, 0 A, rail 0.106 V. Both bridge services
remain inactive. Detailed backup, source checksum and complete trace/analysis
are in the [power campaign](SERVO_POWER_CHARACTERISATION_CAMPAIGN.md).
Pair angle-change test remains separately pending; no other channel enabled.

### First paired upward step/return — completed, 2026-10-08

After fresh support/both-arc/cutoff confirmation, one pair sequence completed:
R33/index 2 and L33/index 5, (0,0) -> (+0.122,-0.122) -> (0,0) rad,
500 ms per phase. Retained 3 A aggregate immediate sampled stop and
4.5..5.5 V powered checks; no transient allowance or retry. Exact two-output
mask throughout, HELLO `0x66`; no other output enabled.

Move/return peaks: 1.565 / 1.569 A, phase means 0.166 / 0.167 A. Minimum
powered voltage: 4.890 V. Operator observed both move correctly with all
looking good. Full trace retained; no measured angular feedback. Shutdown
confirmed; final reset/readback: all 18 disabled, 0 A, rail 0.126 V.
See the [campaign](SERVO_POWER_CHARACTERISATION_CAMPAIGN.md) for phase analysis
and limits. Keep 5.2 V; qualify other joint roles individually before expanding
groups. This does not qualify worst-case simultaneous centring or loaded gait.

### L32 initial centring hold — electrical completion, 2026-10-08

User selected staged order L33, L32, L31, then add R33, R32, R31. Each new
joint needs individual review before inclusion in a group; current firmware
permits only single or pair bench sessions, not three/six-output stages.
One L32/index 4/output 5 hold at 0 rad for 1000 ms completed, 3 A immediate
aggregate sampled stop, no transient allowance or angle change. Peak current
0.191 A, mean 0.064 A, minimum powered voltage 5.177 V. Only L32 enabled.

Operator did not notice movement, suggested it was already close enough,
and heard relay switching. This does not establish actual midpoint/direction
or physical settling. Shutdown confirmed; final reset/readback: all 18
disabled, 0 A, rail 0.072 V. Full trace and requested order/status are in the
[campaign](SERVO_POWER_CHARACTERISATION_CAMPAIGN.md). Next separately approve
one visible L32 move/return after its full arc is checked; no group action.

### L32 visible step/return — completed, 2026-10-08

After separate readiness/clearance confirmation, one 0 -> +0.122 -> 0 rad
sequence completed on L32/index 4 only, 500 ms per phase, same 3 A aggregate
sampled stop and 4.5..5.5 V checks. Move/return sampled peaks 0.709 / 0.546 A;
minimum powered voltage 5.062 V. Operator observed normal upward movement on
positive command then downward return. No measured angular feedback or loaded
body-support qualification. Other 17 outputs stayed disabled.

Full trace/analysis retained in the [campaign](SERVO_POWER_CHARACTERISATION_CAMPAIGN.md).
Shutdown confirmed; final reset/readback: all 18 disabled, 0 A, rail 0.083 V.
Next selected joint is L31/coxa, index 3/output 4, after independent midpoint
and horizontal-arc clearance review. No group or additional joint commanded.

### L31 isolated centring hold — completed, 2026-10-08

After separate midpoint/horizontal-clearance/support/cutoff readiness,
one 0 rad, 1000 ms hold completed on L31/index 3/output 4 only, unchanged
5.2 V supply and immediate 3 A aggregate sampled stop. Peak current 0.125 A,
minimum powered voltage 5.194 V, final 100 ms mean 0.052 A. Other 17 outputs
remained disabled; no angle step, retry or group action.

Operator reports nothing unusual and thinks it was already near midpoint;
no definite movement or measured angle established. Full trace/analysis
retained in the [campaign](SERVO_POWER_CHARACTERISATION_CAMPAIGN.md).
Shutdown confirmed; final reset/readback: 18 disabled, 0 A, rail 0.161 V.
Next separately review/approve L31's ~7° horizontal move and return to
establish visible motion/sign. No further powered command authorized here.

### L31 visible step/return — completed, 2026-10-08

After separate horizontal-arc/cutoff readiness approval, one
0 -> +0.122 -> 0 rad sequence completed on L31/index 3 only, 500 ms per
phase, unchanged 5.2 V supply and 3 A aggregate sampled stop. Move/return
peaks 0.876 / 0.697 A; minimum powered voltage 5.008 V. Operator confirmed
forward swing on positive command, then backward return to the initial
position. No measured angle accuracy; response did not separately assess
sound/strain. Other 17 outputs remained disabled.

Full trace/analysis retained in the [campaign](SERVO_POWER_CHARACTERISATION_CAMPAIGN.md).
Shutdown confirmed; final reset/readback: 18 disabled, 0 A, rail 0.190 V.
L33/L32/L31 individual evidence does not qualify simultaneous left-leg
operation. Next unqualified individual is R32/index 1/output 2, after
separate readiness review. No group/other-joint action run or authorized.

### Sequential neutral request — software prepared, 2026-10-10

Operator confirms zero degrees forms the safe neutral stance and requests
one-at-a-time enabling followed by a weight-support check. The new zero-only
guarded stage path is implemented/tested/built and now **flashed/verified
with the rail physically off**; first supported sequential-zero trial has
now completed (below), with loaded stance still unqualified.
Its first run must use fixed support, unchanged 5.2 V supply, immediate 3 A
aggregate sampled stop and monitored current settlement before each addition.
It has a bounded final hold and torque-off shutdown; unsupported ground
placement during that first centring run is not qualified. See the
[campaign](SERVO_POWER_CHARACTERISATION_CAMPAIGN.md#sequential-neutral-software-batch--2026-10-10)
and [tool runbook](../hexapod-pi-bridge/README.md#sequential-neutral-centring-software-ready-physical-qualification-pending).

Before flash the operator freshly confirmed servo rail physically off and
fixed support. Retained the complete prior 2 MiB flash, programmed and
verified the new firmware. Neutral-capability read-only ACK `0x86`, then
reset and ordinary readback, both showed 18 disabled, 0 A, rail 0.060 V.
Both bridge services inactive; no stage/servo target or relay-on command sent.
Before powered centring: clear every joint arc and freshly confirm operator
readiness. A successful supported pose must precede a separately reviewed
weight-transfer test with a catch for automatic torque loss. No physical
current-limit or regulator change made. True USB cold boot and loaded stance
are not qualified by this reset/rail-off check.

### First supported all-18 sequential neutral — completed, 2026-10-10

Fresh readiness accepted; robot remained on fixed support. One sequence at
unchanged 5.2 V and immediate 3 A aggregate sampled stop closed the shared
rail with PWM off, then added each joint at zero after current settlement,
followed by a 1000 ms supported hold. Exact prefix masks matched throughout.
Peak aggregate current 2.239 A, minimum powered voltage 4.646 V, both during
stage 16 adding R13. Final all-18 hold mean 0.210 A / peak 0.261 A, voltage
minimum 5.169 V. Operator reports all looks great; actual angles not measured.

Shutdown confirmed; relay open. Final reset/readback: 18 disabled, 0 A,
rail 0.178 V. Full source trace, per-stage analysis and annotated record in
the [campaign](SERVO_POWER_CHARACTERISATION_CAMPAIGN.md).
No body-weight transfer, simultaneous startup or gait qualified. Next review
a clearly cued, short caught weight-transfer hold; ensure automatic torque
loss cannot cause a fall. Do not lower unsupported during a timed centring run.

### Guided transfer attempt — coordination deadline, 2026-10-10

All 18 joints sequentially centred to zero. Ready and raise events reached
the chat in the same poll, so no lower cue was given. The 30 s hold expired
before the operator's raised confirmation reached the host routine;
automatic shutdown confirmed. No electrical-limit trip recorded. Operator
confirmed raised/supported. Final reset/read-only: 18 disabled, 0 A, rail
0.0747 V; both bridge services inactive. No automatic retry.

Load transfer remains unqualified. Preserve the censored capture and
operator observation in the [campaign](SERVO_POWER_CHARACTERISATION_CAMPAIGN.md).
Provide live local cues/countdown/control before repeating this short caught
transfer; chat delay must not be handled by bypassing deadlines or stops.

### Local LED cue rehearsal — passed rail-off, 2026-10-10

Operator confirmed LEDs visible, physical servo supply OFF and robot
supported. Updated firmware flashed/verified with full prior-flash backup.
Neutral-only read-only cue contract confirms local shutdown-red override.
No target/stage/enable or relay command during the separate 33 s LED rehearsal.
Operator confirmed blue/green/amber/red and the reducing LED countdown clear.
Final readback: 18 disabled, 0 A, 0.063 V; both bridge services inactive.

Guided transfer now requires interactive local console and LED cues: flashing
blue keep supported; green lower gently (10 s); amber raise onto support,
then type `raised` directly in that console (up to 20 s); red stop. Chat-only
timing is refused. Faults or deadline can still remove torque before the
confirmation: catching support remains mandatory and LEDs never prove rail
or torque state. No new loaded stance trial in this batch. Follow the
[local-console workflow](../hexapod-pi-bridge/README.md#local-cues-for-a-separately-approved-caught-weight-transfer)
and retain fresh readiness before any powered transfer.

### Local-cued caught transfer #02 — observed weight support, 2026-10-10

The operator ran the routine in the Pi SSH console and observed the robot
holding its weight, with some backdrivability judged acceptable. The robot
is now supported again. All 18 joints centred; sampled aggregate peak
0.752 A and powered minimum 5.037 V stayed within the unchanged checks.
The 30 s hold window mixes loaded and externally supported periods, so its
0.438 A mean is not a steady body-weight load measurement.

The `raised` confirmation did not reach the routine before its deadline;
the tool stopped and confirmed relay-open / all outputs disabled. Preserve
that stopped/censored status, not a completed guided-sequence pass. No
independent post-reset voltage check or measured sag/actual angles for this
attempt. See the [operator record](testing-baselines/hardware/neutral-weight-transfer-record-2026-10-10-02.json).
Improve and test the local confirmation interface before a separately
approved repeat; no automatic retry, gait or continuous-load qualification.

### Optical-height centring attempt — stopped on low voltage, 2026-10-10

One supported sequential zero-centering run stopped while adding R31/index
0, sixth output: 4.4077 V below the unchanged 4.5 V minimum, at sampled
current 1.624 A. Stage sampled peak 2.406 A stayed below the 3 A stop.
The tool confirmed relay-open / all-output-disabled shutdown. Stages 1..5
settled; all-18 centring and the requested 10 s hold were not reached.
No retry, firmware change or threshold adjustment. The partial pose is not
the neutral stance for optical-height measurement. See the
[capture](testing-baselines/hardware/neutral-optical-height-2026-10-10-01.json)
and campaign; investigate the supply dip and operator observations first.

Operator subsequently reported everything looked fine and suggested a leg
may have rested against the support. Cause remains unconfirmed. Measured
optical-window height was approximately 130 mm; the operator clarified
35 mm is **foot-to-floor clearance**, not body height. Lowering vertically
by that amount with pose unchanged would put the optical window at an
estimated 95 mm; actual loaded standing height remains unmeasured.
Use 130 mm as a reference for the measured supported pose, not
proof of completed zero centring or a surveyed server-body mounting offset.
No powered repeat is required merely to compare a read-only range capture.

### Mounted stationary sensors — captured without actuation, 2026-10-10

Concurrent 30 s receive-only capture completed: IMU about 24.93 Hz per
channel, MTF about 48.06 Hz per range/flow kind, no recorded parser errors.
Range median 108 mm differs from the approximate 130 mm optical-window
measurement; flow quality raw median 12 is low relative to the earlier bench
capture, despite zero raw motion. Apparent stationary gyro X/Z offset is
about 0.68 degrees/s. Resolve range reference, gyro bias/warm-up and flow
view/texture before treating these as qualified feedback. No servo/relay or
sensor-setting command, firmware reset, drive service or boot-setting change.
Temporary UART overlay removed; drive services inactive afterward. See the
[sensor findings](HARDWARE_IMU_CAMPAIGN.md#mounted-stationary-capture--observe-only-findings-2026-10-10).

Operator confirmed absolute stillness and no suspected object under the
ranger. A later 30 s sensor-only repeat reproduced range median 108 mm and
the approximately 0.68 degrees/s raw gyro X/Z offset. Direct payload audit
rules out the host mounting/unit conversion as its source. Offline bias
subtraction on the independent repeat reduces mean gyro X/Z to about
-0.0052 / -0.0033 degrees/s; no live correction or module calibration was
applied. Range reference and flow quality remain unresolved. See the
[follow-up audit](HARDWARE_IMU_CAMPAIGN.md#confirmed-stationary-follow-up--raw-word-audit--2026-10-10).

Operator confirmed carpet and optical-window height130 mm. That initial
capture read108 mm; later comparisons are now complete, so this is historical
evidence, not an outstanding request for another target swap. Post-restart
wood and near/far blue/white paper show a dominant35..46 mm under-reading.
An explicit **offline-only +35 mm** shadow profile preserves raw data and
reduces median discrepancies to0..11 mm across seven recordings. It neither
updates the sensor nor qualifies flow/height for control. Independent
validation and the underlying factory/physical cause remain open. See the
[research and bounded solution](HARDWARE_IMU_CAMPAIGN.md#mtf-range-calibration-research-and-bounded-shadow-solution--2026-10-11).
No actuation or new target placement is needed for that software replay.

## Gate B — physical power and stop review, before enabling an output

The operator identifies the regulator as a Nuofany UBEC-8A with selectable
5.2/6.0/7.4/8.4 V output and a stated 16 A maximum. Product listings describe
8 A continuous and 16 A peak; neither is a per-servo current limit or proof
of the installed fuse/wire rating. A prior independent EXT measurement was
5.2 V, consistent with the 5.2 V setting, but the selector and replacement
board wiring still need physical inspection. The proposed first joint is
**L33**, the L3 tibia nearest the foot, protocol index **5**. The operator
reports clearance either side and an apparent near-midpoint horn position,
not a measured servo angle; a command echo is not position feedback.
[UBEC-8A listing](https://manuals.plus/asin/B0CN3429PF)

- An operator identifies the battery, regulator, protection/fuse and relay
  wiring, checks polarity and connector orientation, and independently
  verifies the regulated servo supply and expected current capability. The
  Pico's shared-ADC rail reading is supporting telemetry, not the sole proof
  of supply voltage or absence of backfeed. If the means to check supply
  voltage/current are unavailable, stop at Gate A.
- On the **replacement** Servo 2040, inspect whether the USB/external-power
  separation trace is cut or a data-only USB adapter is fitted; do not assume
  the previous board's modification carried over. Pimoroni recommends a
  data-only USB adapter when programming a battery-powered robot to avoid
  back-powering the computer or battery. The board's 10 A external-terminal
  rating does not establish the regulator, wiring, or fuse rating.
  [Servo 2040 power notes](https://shop.pimoroni.com/products/servo-2040)
- Demonstrate that the **physical cutoff** removes servo power independently
  of Pi, USB, Wi-Fi, Pico firmware and relay control. The operator must be
  able to reach it throughout the test. Check what happens to the supported
  robot when torque is removed; do not perform an unsupported fall test.
- Inspect cable clearance, pinched wires, hot components, battery condition,
  mechanical hard stops and the first servo's horn position without trusting
  command echoes. Establish a conservative current/voltage/temperature abort
  envelope from the actual power hardware before energising it.
- Assign one person to the cutoff and one to observe/command, or explicitly
  stop if one person cannot safely do both. Keep people clear of the leg arcs.

## Gate C — supervised, bounded first power (separate approval)

No step in this section is authorised by a successful software test alone.
Confirm the robot is supported and the physical cutoff/abort procedure with
the operator immediately beforehand.

1. Power the regulated servo supply with **all Pico outputs disabled** and the
   relay in its verified open state. Confirm supply behavior and no unplanned
   servo movement. Do not infer relay contact polarity from a software name.
2. Exercise the relay/cutoff path without servo PWM, then return to the
   verified open state. Check supply sag, current and any backfeed; stop on
   unexpected LED, motion, heat, reset or wiring behavior.
3. Using the reviewed single-servo bench path, arm one mechanically safe joint
   at its observed starting position, make only a small predeclared change,
   and return. Keep the other 17 outputs disabled by readback. Abort at once
   on wrong joint/sign, hard-stop approach, excessive current, voltage sag,
   reset, or uncommanded motion. Do not use a whole-body STAND target here.
4. With the robot still supported, verify the manual cutoff and one
   deliberately induced command-loss/watchdog event. Record measured
   output-disable and relay timing. A latched fault must not reconnect or
   re-arm automatically. Restore power only after inspection and fresh
   operator approval.

Stop after any failed gate. Do not work around it by increasing timeouts,
enabling all 18 outputs, or relying on software `SAFE_IDLE` as an emergency
stop.

## Later stages, not part of first power

1. Repeat bounded joint/order/sign tests for all 18 channels, then supported
   multi-joint poses and loaded foot-switch sensing.
2. Qualify direct-USB supported stance and power-loss behavior before any
   tethered floor gait. Specify how the robot is caught if torque disappears.
3. Only then qualify the manually armed Wi-Fi path under load, interference,
   USB/Wi-Fi/Pi/server faults and clock jumps. Never silently switch links or
   reissue an expired target with a fresh lease.
4. The operator now reports both sensors mounted. Record their actual
   sensor-to-body rotations and offsets, verify IMU axes and stationary
   bias, and check downward range/flow validity at the intended chassis
   height and floor texture. Qualify timing and uncertainty before
   incorporating readings into estimation or navigation. Begin with
   non-actuating acquisition; preserve the simulation regression gates.

## Trial record

For each attempt record: date/operator, tree/firmware/binary hashes, hardware
and wiring revision, support and cutoff arrangement, supply measurements,
link/configuration, enabled-servo mask, target/actual visual motion, command
and applied-ACK ages, output-disable/relay timing, sensor/rail/current logs,
abort reason, and the decision **pass / stop / repeat after repair**. Record
what remained physically powered after stopping.

See [hardware bridge campaign](HARDWARE_WIFI_BRIDGE_CAMPAIGN.md) and
[Pi deployment preparation](PI_ASYNC_DEPLOYMENT_PREPARATION.md) for transport
and sensor qualification still open.
