# Raspberry Pi 5 robot bridge

This is the selected on-robot Wi-Fi/USB bridge, with the control server still
off-robot. It is a standalone Linux C++17 service; it does not run gait,
invent Pico acknowledgements/heartbeats, replay targets, or auto-arm motors.
The FNK0104N ESP implementation is retained as an alternative.

Status (2026-10-06): Pi-native tests and a physical, diagnostics-only
mutual-TLS Wi-Fi → Pi → Servo 2040 read path pass with the servo rail
disconnected. Power isolation, the 2 ms control cadence and powered operation
are **not** qualified. Opt-in async modes passed Pi-native pseudo-USB tests;
100 Pi-local and 120 cross-host rail-disconnected unchanged-angle async targets
also passed against the actual Pico, followed by the expected latched watchdog
rejection. Sustained loaded/interfered Wi-Fi and a powered safe state remain
untested. The robot-specific diagnostics unit is installed but inactive, with
a narrow bridge-port firewall active. The current-session WSL–Pi clock bound
was below 4 ms after the time-service repair; remeasure after sleep/resume and
before each trial.
The program defaults
to **authenticated synchronous diagnostics only**.

## Build and test

On Raspberry Pi OS/Linux, install a C++ toolchain, CMake and OpenSSL development
headers (`build-essential cmake libssl-dev`; tests also need `python3 openssl`).
From the repository root:

```bash
cmake -S hexapod-pi-bridge -B hexapod-pi-bridge/build -DCMAKE_BUILD_TYPE=Release
cmake --build hexapod-pi-bridge/build -j4
ctest --test-dir hexapod-pi-bridge/build --output-on-failure
```

Tests run the real daemon over mutual TLS and a pseudo-terminal, checking Pico
HELLO/ACK, stream fragmentation, stale replies/commands, one-owner exclusion,
forbidden motor commands, reconnect, USB unplug and bounded response failure.
Both TLS 1.2 and TLS 1.3 are exercised, together with USB process locking,
private-key permissions and CLI validation. The session and record decoder live in `hexapod-common` and are also used by
the ESP bridge. No TLS test keys are deployed or committed.

## Credentials and launch

Provision a robot-specific trust relationship: a CA accepted by the Linux
server for the Pi certificate, and a CA accepted by the Pi for the server's
client certificate. Prefer a stable, unique DNS name for the Pi certificate's
DNS subjectAltName and serverAuth usage; the Linux client certificate needs
clientAuth usage. Both the control host and Pi must resolve that name to the
same current Pi address. A numeric IP SAN is still supported for fixed-address
deployments; it requires certificate replacement if the address changes.
Keep CA private keys off the robot.

The Pi bridge private key must be owned by the service user and have no
group/other permissions (`0600`). Protect the OS and storage too: file
permissions are not encryption or protection against physical/root access.
This Linux deployment does not use the ESP's encrypted NVS/eFuse provisioning.
Maintain a synchronised wall clock on **both** machines. The TLS ingress record
rejects commands older than 100 ms or more than 20 ms into the future; these
are software bounds, not a measured guarantee of applied target age.

From the repository root, on a servo-off bench:

```bash
hexapod-pi-bridge/build/hexapod-pi-bridge \
  --serial-device /dev/serial/by-id/REPLACE_WITH_YOUR_SERVO2040 \
  --client-ca /secure/linux-client-ca.pem \
  --bridge-cert /secure/pi-ip-san.pem \
  --bridge-key /secure/pi-private-key.pem
```

Optional flags: `--listen <IPv4>` (default `0.0.0.0`) or
`--listen-interface <NAME>` (binds that interface's current IPv4 and exits
if it changes), `--port <1..65535>`
(default `9872`), `--allow-actuation` (default **off**), and `--help`.
Restrict the port to the control server with the robot firewall and use a
trusted network; no public port forwarding. USB CDC uses raw termios at
115200 (USB CDC baud is not the UART's electrical baud).

From `hexapod-server/` on the off-robot server, use `Runtime.Mode="serial"`:

```bash
./build/hexapod-server --config config.txt \
  --hardware-link wifi --hardware-host hexapod-pi.home.arpa --hardware-port 9872 \
  --hardware-ca-file /secure/pi-ca.pem \
  --hardware-client-cert /secure/linux-client.pem \
  --hardware-client-key /secure/linux-client-key.pem
```

Replace the example name with the robot name actually configured in DNS and
the Pi certificate's DNS SAN. Numeric IPv4 remains available with an IP SAN.
For future qualified powered trials, use the disabled-at-boot client firmware,
explicitly enable bridge `--allow-actuation`, and separately request the
server's `--arm-servos-after-first-target`. The bridge flag only permits
commands: it does not enable servos. The legacy USB client can enable output
at boot; this service cannot make that legacy firmware safe.

## Sequential neutral centring (software-ready; physical qualification pending)

`tools/bench_neutral_stance_supported.py` uses optional firmware capability
bit 7 and zero-only stage command `0x1D`; it never falls back to normal driving.
The 2026-10-10 extension is flashed/verified; rail-off capability checks pass.
`probe_pico_rail_off.py --require-neutral` verifies its grant without sending
a stage or relay command; reset after this watchdog-backed probe before
the next session. One supported all-18 sequential-zero/1 s hold completed:
peak sampled current 2.239 A, minimum 4.646 V during centring; final supported
hold mean 0.210 A, minimum 5.169 V. Operator reports all looks great; shutdown
and final outputs-off readback passed. Loaded stance, simultaneous startup
and gait remain unqualified. See the [campaign](../docs/SERVO_POWER_CHARACTERISATION_CAMPAIGN.md).
All prior single/pair
tests remain distinct from this new path and do not qualify loaded stance.

The fixed order is L33,L32,L31,R33,R32,R31, then corresponding L2/R2 and
L1/R1 joints, always tibia -> femur -> coxa. A run enables only the explicitly
selected prefix (`--servo-count`, default 3, maximum 18). It closes the common
rail once with PWM off; after baseline settling it adds one zero-degree joint
at a time. At least 500 ms dwell and 150 ms stable current are required before
the next addition. Settlement requires aggregate current no more than 0.2 A
above the previous steady baseline, with window spread <=0.15 A. These are
diagnostic stopping rules, not hardware ratings or per-servo sensing. Failure
to settle within 3 s stops the sequence, without relaxing the rule.

The unchanged immediate total sampled-current ceiling is at most 3 A, with
4.5..5.5 V checks at the unchanged 5.2 V regulator setting. Startup rail rise
must occur within 100 ms. Final supported hold is bounded to 100..10000 ms;
the whole host session to 50 s. Firmware independently enforces one-at-a-time
increments, 500 ms dwell, 250 ms freshness and a 60 s absolute session limit.
Every completion/error attempts relay-off and all-PWM-off, with mask readback;
neutral shutdown latches until reset. Samples can miss faster current peaks.
All outputs sharing the rail still consume electronics/holding current:
staggering PWM does not solve insufficient continuous supply capacity.

From the repository root, **plan-only**, no serial access:

```bash
python3 hexapod-pi-bridge/tools/bench_neutral_stance_supported.py \
  --serial-device /dev/serial/by-id/usb-Raspberry_Pi_Pico_E66598541B622B33-if00 \
  --servo-count 18 --hold-ms 1000 --max-current-a 3
```

Execution additionally requires a new `--capture-json` path, `--execute`,
`--confirm-fixed-support`, `--confirm-cutoff-operator-ready`,
`--confirm-zero-is-safe-neutral` and `--confirm-all-joints-clear`. Use a fixed
platform/sling: do not hand-hold during positioning. The first zero command
can move a joint substantially; visual clearance and neutral verification
cannot be inferred from command echo. The capture is reserved with exclusive
creation/0600 before serial access and fsynced before compact stdout; existing
files/symlinks are refused. It records each stage, aggregate samples and
stop/shutdown results. Interrupted pending files are not shutdown evidence.
Use `tools/analyze_servo_power_capture.py` for separate per-stage statistics;
do not pool staged sequences with fixed single/pair trials.

**Do not lower the robot unsupported during this centring trial.** Its timed
end or any safety trip removes torque. First confirm supported whole-body
current/voltage and observed geometry, then separately review a tethered
weight-transfer test with support that catches it after torque loss. Physical
stance/walking, all-joint direction/limits and loaded current remain unqualified.

## Two-servo bench (bounded R33+L33 trials completed; not a gait driver)

`tools/bench_servo_pair_supported.py` reuses the single-tool supply/cleanup
loop but sends one atomic pair target command (`0x1C`), not successive single
targets or ordinary drive commands. It requires new firmware explicitly
granting paired isolation (HELLO bit 6), watchdog and safe boot. Single-servo
bit 3 and powered-baseline bit 4 cannot combine with pair mode. Visible-step
bit 5 is additionally required for ~7° moves. Firmware locks the first two
distinct ascending IDs for the session and rejects other channels/drive paths.
Exactly two outputs must read enabled throughout the test; all other 16 remain
disabled. Every valid complete pair refreshes the unchanged 250 ms watchdog.

From the repository root, **plan-only** examples for R33/index 2 and L33/index 5,
after separately reviewing the actual resting positions and clearances:

```bash
python3 hexapod-pi-bridge/tools/bench_servo_pair_supported.py \
  --serial-device /dev/serial/by-id/REPLACE_WITH_YOUR_SERVO2040 \
  --joint-indices 2 5 --observed-start-rads 0 0 --hold-only \
  --hold-ms 500 --max-current-a 3 --capture-json /tmp/r33-l33-pair-hold.json

python3 hexapod-pi-bridge/tools/bench_servo_pair_supported.py \
  --serial-device /dev/serial/by-id/REPLACE_WITH_YOUR_SERVO2040 \
  --joint-indices 2 5 --observed-start-rads 0 0 --delta-rads 0.122 -0.122 \
  --visible-step --hold-ms 500 --max-current-a 3 \
  --capture-json /tmp/r33-l33-pair-step.json
```

These commands **do not open serial or create a capture**. Executing requires
`--execute`, `--confirm-robot-supported`, `--confirm-cutoff-operator-ready`,
`--confirm-both-start-angles-observed`, and `--confirm-both-arcs-clear`, following
fresh physical review/approval. First qualify the pair's hold before separately
approving its step. Previously centred joints can drift after torque-off;
the first pair command may move both. Based on single-joint observations,
positive R33 and negative L33 should both lift feet, but this must be visually
confirmed; there is no measured servo position feedback.

The 3 A example is an **aggregate immediate sampled stop**, not 3 A per servo
and not an automatic approval of that limit. Pair centring may exceed it;
retain the stop, do not automatically raise it or retry. Remain at 5.2 V:
powered voltage checks remain 4.5..5.5 V, and 6 V is not accepted. Durations
remain 100..500 ms; no extended hold, transient allowance or PWM-off baseline
is offered for pairs. Software stops both outputs and opens the relay on
completion/failure; the independent physical cutoff remains available.

Execution requires a new `--capture-json` file, reserved with mode 0600 **before
serial access**; existing files/symlinks are never overwritten. Full successful
or stopped trace is flushed to that file after software cleanup, before a
compact stdout summary. An interrupted `capture_pending_not_shutdown_evidence`
record is not proof of shutdown or a completed trial. Each sample retains both
joint IDs and commanded angles, plus aggregate voltage/current and phase/time.
Use `tools/analyze_servo_power_capture.py` on complete captures: reports retain
the pair identity and reject pooling with single-servo/different-pair trials.
Neither tool automatically qualifies all-servo enabling or per-servo current.

The pair firmware builds, and host/fault tests also pass natively on the Pi
without accessing serial. It was flashed/verified on 2026-10-08 and one
supported near-centred R33+L33 hold completed (500 ms, 0 rad, 3 A total stop).
Sampled hold peak 0.106 A, minimum powered voltage 5.192 V. One subsequent
~7° upward pair step/return also completed: peaks 1.565/1.569 A, minimum
powered voltage 4.890 V. Operator observed normal movement/return; final all
outputs off, 0 A, low rail. These are bounded supported-body tibia trials,
not worst-case initial correction, all-channel or loaded-gait qualification.
Before each further live use, obtain fresh
operator readiness; preserve/reset/verify as needed, with no automatic retry.
See the
[campaign](../docs/SERVO_POWER_CHARACTERISATION_CAMPAIGN.md).

### Local cues for a separately approved caught weight transfer

The chat-only guided attempt centred all 18 joints but timed out before its
raised confirmation arrived. Do not use chat to time a short transfer.
`--operator-guided-transfer` now requires `--local-cues`, all 18 joints,
exactly `--hold-ms 30000`, `--confirm-catch-support` plus the existing four
readiness confirmations. Execution also requires **interactive stdin**;
pipe/background/chat control is refused before serial access or file creation.
Use a supervised Pi console or interactive SSH terminal (`ssh -t`), with
someone able to type `raised` directly after the robot is on its support.
Do not use this if direct console access or catching support is impractical.

| Cue on the six RGB LEDs | Action |
| --- | --- |
| Flashing blue | Keep on the fixed support while joints centre sequentially |
| Flashing green; LED count reduces over 10 s | Lower gently onto feet, keeping the catch immediately underneath |
| Flashing amber; LED count reduces over the remaining 20 s | Raise onto support now, then enter `raised` and Enter in the local console |
| Red, lost flashing or unexpected indication | Keep/re-establish support; stop the test |

Blinking is 2 Hz at moderate brightness. The Pi independently updates LEDs
and prints a per-second local countdown while polling masks/voltage/current
and refreshing targets. Reply `raised` directly in this console, **not in
chat**; `stop` or Ctrl+C requests immediate shutdown. Routine shutdown follows
the raised confirmation. A fault or the 30 s absolute transfer limit still
removes torque immediately, including without confirmation. Thus the catch
must remain in place. LEDs do not measure position/load or prove power is off.
Steady boot green is not a lower cue. No automatic retry or deadline extension.
Unchanged limits: 3 A maximum immediate aggregate sampled stop, 4.5..5.5 V,
250 ms firmware freshness, 50 s host / 60 s firmware absolute session.

The tool reads neutral-only cue contract `0x1E` before sending any stage or
relay-on command. Missing shutdown-red firmware is refused. Firmware forces
red on neutral shutdown and rejects late green writes. Normal servo-driving
and LED semantics outside neutral mode are unchanged.

From the repo root, **plan-only; no power or serial access**:

```bash
python3 hexapod-pi-bridge/tools/bench_neutral_stance_supported.py \
  --serial-device /dev/serial/by-id/usb-Raspberry_Pi_Pico_E66598541B622B33-if00 \
  --servo-count 18 --hold-ms 30000 --max-current-a 3 \
  --operator-guided-transfer --local-cues
```

Execution requires fresh readiness, the existing `--execute` and four
confirmations, `--confirm-catch-support`, and a new `--capture-json`. First
perform the LED-only rehearsal with servo supply physically OFF:

```bash
# Plan only by default. This tool has no relay, enable or target commands.
python3 hexapod-pi-bridge/tools/rehearse_neutral_cues.py \
  --serial-device /dev/serial/by-id/usb-Raspberry_Pi_Pico_E66598541B622B33-if00
```

Separately reviewed execution adds `--execute --confirm-servo-supply-off`
and a new `--capture-json` path. Rehearsal is 3 s blue, 10 s green, 20 s amber,
then red. **Do not lower or move the robot during rehearsal.** It uses only
HELLO safe boot, LED info/colour and read-only mask/state commands; it refuses
live outputs or rail >=0.5 V and checks them throughout. No actuator-stop
command is sent even on rehearsal failure. Capture is reserved exclusively
before serial, and preserves successful/stopped traces. `probe_pico_rail_off.py
--require-neutral-cues` verifies the new contract without stage/relay/LED
writes; reset after its watchdog-backed ownership expires before another
session.

Installed firmware and one LED-only rehearsal passed on 2026-10-10; operator
confirmed colours and shrinking countdown were clear. Final readback:
18 disabled, 0 A, 0.063 V. No powered transfer in this batch. See the
[campaign](../docs/SERVO_POWER_CHARACTERISATION_CAMPAIGN.md) for artifacts.

## Single-servo bench candidate (not deployed)

The direct-USB bench tool is separate from the Wi-Fi drive service. It
requires new Pico firmware granting `BENCH_SINGLE_SERVO` plus the 250 ms
watchdog; older firmware is rejected before any target. By default it only
prints its bounded plan and does not open USB. Example from the repository
root, with placeholder values that must be replaced after physical review:

```bash
python3 hexapod-pi-bridge/tools/bench_single_servo_supported.py \
  --serial-device /dev/serial/by-id/REPLACE_WITH_YOUR_SERVO2040 \
  --joint-index 0 --observed-start-rad 0.0 --delta-rad 0.02 \
  --max-current-a 1.0
```

This example **does not execute**. A later supervised run requires
`--execute`, `--confirm-robot-supported`,
`--confirm-cutoff-operator-ready`, and `--confirm-start-angle-observed`.
For the first supported power-up, use `--hold-only` without `--delta-rad` to
command only the inspected starting angle for one bounded hold; this does
not prevent an initial jump if the true servo angle differs. Observe and
stop before using a nonzero delta in a separate run. After relay-close ACK,
the tool samples rail voltage, current and the enable mask for up to 100 ms
while the physical relay settles; it stops if the rail never reaches the
expected voltage. Successful and stopped trials emit JSON with every sampled
voltage/current, its phase, elapsed time and commanded angle, plus whether an
angle-step ACK and software shutdown were confirmed. Peak current includes
relay startup. These readings remain sampled telemetry, not servo position
feedback or a hardware current limiter.

After the starting hold is qualified and larger-arc clearance is separately
confirmed, `--visible-step --delta-rad 0.122` requests approximately +7° and
return on that one joint. This explicitly negotiated path requires HELLO bit
5 (`BENCH_VISIBLE_STEP`) in addition to isolation/watchdog/safe-boot; missing
capability stops before any target or relay command. It caps requested delta
at 7°, leaves the ordinary +/-0.035 rad host limit unchanged, and cannot combine
with extended holds, unloaded-statistics, powered-baseline or transient
allowances. Phase durations remain 100..500 ms and the absolute calibration
angle bound remains active. Review the starting position, entire move/return
arc and current limit with the operator; do not use this option to probe a
mechanical stop. The first target still may move the joint. Direction and
angular accuracy need observation, not commanded-angle echoes.

For an explicitly reviewed unloaded-spare settling capture, `--hold-only`
can use `--transient-current-a` (higher than `--max-current-a`, at most 3 A)
and `--transient-ms` (1..150 ms). The absolute peak limit still stops immediately;
consecutive sampled current above the normal limit stops once that duration is
reached. A below-limit sample resets the timer. This is a sampled guard, not
a continuous hardware limiter or a guarantee against unsampled spikes.
Execution requires `--confirm-servo-unloaded`. Ordinary loaded step/return
trials cannot use the transient path. An explicitly reviewed unloaded spare
can use `--unloaded-statistics` for start/step/return captures with that same
bounded envelope; it also requires `--confirm-servo-unloaded` and does not
claim an observed starting angle. Ordinary hold duration remains 100..500 ms
per phase. A separately reviewed `--extended-hold --hold-only` capture may
hold one unchanged target for up to 1000 ms, without a transient allowance.
It does not extend step/return trials, raise any default limit, change firmware
watchdog timing or imply that 3 A is safe for every servo. The reviewed
`--max-current-a` remains an immediate sampled stop throughout the hold;
voltage checks, one-channel isolation and relay/disable cleanup remain active.
`--sample-interval-ms` accepts 5..40 ms (default 40); serial time is additional.
The unloaded hold can use `--confirm-servo-unloaded` instead of claiming an
observed starting angle, and JSON records that distinction. Without these
explicit options the original immediate current stop is unchanged.

For an explicitly supervised unloaded comparison, combine
`--unloaded-statistics --powered-baseline-ms 100` with the ordinary bounded
start/step/return settings. New firmware must grant HELLO bit 4; otherwise the
tool stops before sending a target. It selects the one bench target while
the relay is open, disables all PWM again, closes the relay, samples a
50..100 ms powered/PWM-off plateau, then activates only the selected output
and captures `motor_enable`, `small_move` and `return`. The preparation PWM
is never powered. Reads do not refresh the existing 250 ms watchdog; a late
baseline stops before re-enable at a 200 ms host margin. No automatic retry
or all-channel enable is included. PWM-off baseline uses the normal current
limit immediately, not the motor's transient allowance. Ordinary runs without
this flag retain their original sequence.

Read-only phase statistics (no relay, PWM or serial access):

```bash
python3 hexapod-pi-bridge/tools/analyze_servo_power_capture.py \
  docs/testing-baselines/hardware/servo-power-statistics-2026-10-08/trial-*.json \
  --baseline docs/testing-baselines/hardware/l33-unloaded-spare-2026-10-08.json
```

The report separates startup/initial positioning, warm angle changes and
return; retains stopped attempts; and reports sampled peak, time-weighted
mean/RMS, voltage, approximate electrical energy and final-tail current.
Baseline subtraction is aggregate and provisional, not per-servo sensing.
The four completed tiny unloaded steps peaked at 0.102–0.110 A; the earlier
unknown-start-position hold peaked at 1.561 A. This does not qualify loaded
movement or simultaneous enable. See
[`SERVO_POWER_CHARACTERISATION_CAMPAIGN.md`](../docs/SERVO_POWER_CHARACTERISATION_CAMPAIGN.md).

Separate direct-USB tools must release firmware session ownership before
the next tool's HELLO. The recorded 2.2 s idle separation exceeds the current
2 s firmware host-liveness interval; this is not a changed drive timeout.
An `ALREADY_PAIRED`/mis-sequenced reply must stop the bench attempt, not trigger
an automatic powered retry. Reset latched bench faults and verify rail-off
and all outputs disabled before another attempt.

On 2026-10-08 the unloaded same-model spare completed a 500 ms hold with a
1 A normal / 3 A absolute / 100 ms transient envelope: a sampled 1.56 A peak
fell below 1 A by 153 ms and settled near 0.08 A by 300 ms. See the capture in
`docs/FIRST_POWERED_BRINGUP.md`; this does not qualify loaded robot movement.
A completed bench target leaves a
watchdog fault latch after expiry, so reset and repeat the all-disabled,
downstream-rail-off check before another trial. Routine supported tests use
the verified relay for motor power; keep the independent physical cutoff
within reach and use it if relay shutdown cannot be confirmed.
The firmware build and host tests passed. The replacement board was flashed
and its isolated-bench capability read back with the servo rail cut off on
2026-10-08. A supported L33 midpoint hold passed; a small-angle retry stopped
at the original immediate 1 A threshold. The unloaded longer hold above confirms
settling after a brief peak, while direction/travel remain unqualified. Follow
`docs/FIRST_POWERED_BRINGUP.md` and review the
actual joint angle and power envelope before enabling a servo.

## Read-only link probe

On a servo-off bench, with the bridge running **without** `--allow-actuation`,
the off-robot host can check TLS, the Pico handshake, all 18 output-disable
bits, state validity and read RTT without launching the control server:

```bash
python3 hexapod-pi-bridge/tools/probe_bridge_readonly.py \
  --host 192.0.2.10 --tls-name hexapod-pi.home.arpa --port 9872 \
  --ca /secure/pi-ca.pem \
  --cert /secure/linux-client.pem --key /secure/linux-client-key.pem \
  --samples 100 --period-ms 50
```

The tool sends only `HELLO`, `GET_SERVOS_ENABLED` and
`GET_FULL_HARDWARE_STATE`; it fails if an output is enabled or the reported
rail voltage exceeds 0.5 V. It connects to the pinned IPv4 address while
checking the Pi certificate's matching DNS SAN (`--tls-name`); omit that option
only if the certificate has a matching IP SAN. It emits JSON with RTT
p50/p95/p99/max. This is a **diagnostic read RTT**, not
target-application age or a control-loop qualification. Wait at least 2.2 s
between sessions for the bridge's owner-release quarantine.

The September 2026 bench exposed 830 ms of Pi-versus-WSL clock skew: the
bridge correctly rejected the first request before USB forwarding. The tool's
optional `--timestamp-offset-ms` is for a *measured, temporary, read-only*
bench comparison; it is not a production clock fix and does not change the
bridge or server freshness rules. Synchronise the off-robot host and Pi before
connecting the real server. In that bench, Wi-Fi read RTT p50/p99 was
8.21/10.23 ms versus direct Pi USB 1.94/1.96 ms; the configured hardware bus
period is 2 ms. See the [campaign](../docs/HARDWARE_WIFI_BRIDGE_CAMPAIGN.md)
before any powered trial.

## Asynchronous boundary: read-only prototype

The first asynchronous slice is `AsyncTargetScheduler`, a Pi-local policy
component with a deterministic CTest. It keeps only the newest authenticated
target per ownership epoch, bounds its lease, admits at most one Pico command
in flight, and distinguishes a queued or dispatched target from one actually
ACKed by the Pico. A local deadline check faults on a missing ACK or expired
applied target even if network traffic stops. Disconnect, late/NACKed ACK,
and a new epoch clear cached work; a new epoch starts disarmed and requires
an external authorization decision. Its authorization API now requires
evidence of a negotiated Pico target watchdog, disabled-output readback and
an explicit operator re-arm. The bridge now assembles that evidence only in
the separate opt-in `--async-drive` mode; normal and read-only modes cannot.

An additional test-only `AsyncUsbWorkCoordinator` composes that target policy
with periodic state acquisition. It admits one Pico USB request at a time,
gives an unexpired target priority only while the last state acquisition is
still fresh, and refuses to dispatch a
target whose original lease elapsed while a state read was in flight, and
requires a matching Pico reply before recording application. Missing, late,
invalid and mismatched replies fault the epoch; a maximum state-read gap
prevents silent starvation under sustained targets. State sample time is the
USB request start, never the delayed reply. Its deterministic CTest covers
these boundaries and epoch changes. The opt-in drive loop now uses this
coordinator for USB work. The policy itself remains deterministic and I/O-free;
powered safe-state qualification remains open.

An additional virtual-USB cross-binary test launches the actual interactive
`hexapod-server` and Pi daemon, sends refreshed local STAND commands, checks
multiple Pico-applied targets, then requires SAFE_IDLE to close the one-use
session. Its optional 30-second software soak applied 1,404 virtual targets
without a hold or reconnect; it is not a loaded Wi-Fi or powered test.

`hexapod-common` now contains a distinct, version-1 asynchronous frame codec.
Its little-endian frame is `HXA1 | version:u16 | kind:u8 | flags:u8 |
payload_length:u16 | epoch:u64 | sequence:u64 | created_unix_us:u64 |
valid_for_us:u32 | payload | CRC16:u16`, with a 128-byte payload ceiling.
The five kinds are `Hello`, `Target`, `TargetAck`, `State`, and `Fault`.
`TargetAck` distinguishes Pi acceptance from a real Pico-applied ACK. A target
contains 18 finite float angles in protocol wire order. A state contains the
existing full-hardware-state payload, marked by acquisition time and sample
sequence; its angles remain **command echoes**, not measured servo positions.
Unsupported versions, flags, lengths, non-finite values and malformed frames
are rejected. No old synchronous frame is reinterpreted as an async frame.

The target ingress helper deducts transit age and a caller-established bound
on host/Pi clock disagreement from the lease *before* queueing. The server-side
`AsyncStateMailbox` accepts only increasing sample IDs from the current epoch,
keeps one unread sample, rejects an aged sample and lets a consumer take each
sample at most once. This does not yet decide how the server should schedule
its estimator and bus fault rules when fresh state arrives slower than 2 ms.

The bridge executable now has an **opt-in diagnostic** `--async-readonly` mode.
It uses a distinct async-v1 HELLO over mutual TLS, obtains Pico protocol
ownership, verifies all 18 reported servo outputs are disabled, then asks the
Pico for full state locally every approximately 20 ms and pushes a timestamped
sample without waiting for a server read request. It never sends a target,
enable command or heartbeat. `--async-readonly` and `--allow-actuation` are
mutually exclusive. Invalid/mixed wire formats, stale HELLO, target input,
Pico NACK/timeout and enabled outputs close the connection; reconnect has the
existing 2.2 s owner-release quarantine. The USB/TLS integration test uses a
pseudo-USB Pico. A separate off-robot diagnostic observer consumes the
async-v1 state stream; a library-only observe-only adapter can feed
`RobotRuntime`, but the diagnostic executable does not use it. A real-Pi
diagnostics-only read path passed with the servo rail disconnected; it is not
powered qualification. The existing `--hardware-link wifi` server does not
speak async-v1 and must not be connected to this mode. Normal Wi-Fi mode
remains synchronous.

The Pico state format has no acquisition timestamp. The Pi therefore stamps
the outgoing state with the start of its USB read, a conservative lower bound,
not the reply time. A reply arriving at or after the 100 ms state lease is
rejected; the TLS output deadline is also capped at that original expiry.
The pseudo-USB test delays a reply to verify its USB wait remains visible in
the sample age, and rejects a reply beyond the lease.

State delivery in this read-only mode is non-blocking: a slow TLS receiver
cannot make the Pi wait through a network-write timeout before its next USB
poll. The output queue holds one immutable in-flight frame and at most one
replaceable latest state. An expired in-flight frame closes the link; old
pending states are dropped. USB writes still have their own bounded deadline,
and TLS authentication precedes polling. This is not a real-time guarantee or
an actuation-capable scheduling design.

On a rail-disconnected diagnostic bench only, the existing bridge command
above may be extended with `--async-readonly`; use the separate
[`hexapod-async-state-observer`](../hexapod-server/README.md#asynchronous-state-observer)
to consume its state stream. Do not enable servo power to test this mode.

### Opt-in asynchronous driving software — not powered qualified

`--async-drive --allow-actuation` is a separate software path, not an upgrade
of `--async-readonly`. It requires `--rearm-file PATH` and a measured
`--clock-uncertainty-us N` (1–50000). The re-arm file must have an absolute
path in a directory owned by the bridge user and not writable by others. It
must be a regular, owner-only file created within the last 60 seconds,
containing exactly `REARM_ASYNC_V1` followed by a newline.
The bridge consumes it after mutual TLS, a fresh `DriveHello`, Pico watchdog
**and safe-boot** grants, and an all-outputs-disabled readback. No reconnect
can reuse it; after that session closes, the bridge process exits. Never
pre-provision the token in an automatically restarting service.

Fresh targets retain their server creation time and expire while queued; the
Pi never converts Wi-Fi arrival into a new full lease. It reports separate
Pi-accepted and Pico-applied ACKs, serializes Pico state/target work, gives
due state reads priority over continuing target traffic, and
enables outputs only after the first target ACK and an enabled-output readback.
The host-tested Pico watchdog cuts outputs and relay after 250 ms without a
complete target. USB-only firmware now also boots with outputs disabled;
older watchdog-only firmware is rejected by the safe-boot capability check.
Do not request the Pico watchdog grant in a separate preflight and then wait
through the Pi's 2.2 s startup quarantine: the Pico's 2 s host-liveness
timeout will correctly latch it off before the drive session starts. The
rail-off bench preflight requests only safe-boot capability; the Pi negotiates
watchdog capability after quarantine.

This is **software validation, not permission to power the robot**. The new
USB-only firmware was flashed; 100 Pi-local and 120 cross-host Wi-Fi
unchanged-angle targets passed with the servo rail physically disconnected.
Torque-off may make a standing robot fall. Short-run clock offset and
state/target ages are recorded in the campaign, but sustained drift and
loaded/interfered Wi-Fi behavior are not qualified. A 123 ms round-trip
outlier exceeded the 100 ms target lease; stale commands must fail closed.
The earlier 830 ms host/Pi skew would reject short targets.
Servo angles in state packets remain command echoes, not measured positions.

For a supervised **rail-disconnected** bench only,
`tools/probe_pico_rail_off.py` sends HELLO and two read-only requests, checks
all outputs disabled and rail voltage below 0.5 V. Its `--require-bench`
option requests the watchdog, safe-boot and isolated
single-servo capability bits without sending any target or relay command;
reset the Pico afterward because an idle watchdog session may latch a fault.
On the replacement board this rail-off capability check passed on 2026-10-08;
it does not qualify powered movement. The separate
`tools/bench_async_drive_rail_off.py` requires an explicit confirmation flag,
performs that preflight, sends only the already-commanded angles, and checks
the Pi/Pico ACK chain and watchdog latch. Its optional `--target-count` is
bounded to 100 at 20 ms spacing for local timing measurements. Neither script
qualifies the powered robot or measures true servo position.
For a supervised cross-host rail-off test, `tools/measure_clock_pair.py`
estimates short-run offset bounds, then
`tools/bench_async_drive_wifi_server_rail_off.py` and
`tools/bench_async_drive_wifi_rail_off.py` exercise one-use Pi ownership and
mutual TLS over the LAN. Both require the rail-disconnected confirmation;
the target payload is still only the Pico's existing command echo. The
measured clock bound must be supplied explicitly and refreshed for every
bench, never copied into a deployed service from a previous run.

For the installed role-separated credentials/DNS identity, prefer the
[C++ production-link rail-off probe](../hexapod-server/README.md#production-tls-rail-off-async-probe)
instead of repurposing those older combined-certificate fixture helpers. Never
disable hostname verification or use a purpose-limited leaf certificate as a CA.
This probe exercises the real server adapter; independent4 ms target production
is essential—waiting for each ACK recreates a synchronous bus and can age targets.
The sender retains the100 ms nominal lease and shortens it by the measured bound.

`HEXAPOD_ASYNC_USB_TRACE=1` explicitly enables request command/sequence, reply
chunk/decoded sizes and ingress wire/remaining lease logging on the Pi. It is
off by default, contains no credentials or angle payloads, and changes no
deadlines or ownership. Times are Pi-local monotonic, not cross-host clock reads.
Server fault logs now include state/target/ACK counts; clock-preflight logs also
show handshake duration and signed timestamp differences. These are diagnostic
intervals, not a tighter synchronization guarantee.

The2026-10-14 main-hub rail-off run passed unchanged targets, lease starvation
and expired-target rejection, with expected firmware watchdog latches and a
final18-output-off readback. Installed bridge binary was **not** replaced and
no drive unit was installed. Its `bridge.env`/diagnostics manifest were then
updated through the installed manifest workflow to replacement board
`E66598541B622B33`. Package verification and a no-change deployment plan passed;
both bridges remained inactive. Binary, credentials, firewall and startup guards
were unchanged. The longer rail-off test was deferred by the owner.
Neither the short bench nor software tests qualify powered walking.

## Supervised deployment

The deployable template is **diagnostics-only**. It contains no actuation
option and no systemd `[Install]` section, so it cannot be enabled as a boot
service. It may be manually started only after the direct-USB, read-only
rail-off preflight.
This is not an async-drive unit. The diagnostics-only unit was installed on
the Pi on 2026-10-05 and verified `static`/`inactive`; the repository build
itself never starts a service. Keep the physical battery cutoff off while
preparing a read-only test.

### Offline credential bundle

Run this on a trusted Linux provisioning host, **not the Pi**, from the
repository root. Choose an absolute output path outside the repository whose
parent directory already exists and is access-controlled:

```bash
python3 hexapod-pi-bridge/deploy/credentials.py create \
  --output /secure/offline/hexapod-robot-001 \
  --pi-dns REPLACE_WITH_CONFIGURED_ROBOT_DNS_NAME
```

The tool refuses an existing destination, creates a private directory, and
emits two independent CAs and purpose-limited leaf certificates. The Pi leaf
has the exact DNS SAN; the control-host leaf has clientAuth only. Add
`--pi-ip RESERVED_IPV4` if a second, fixed-address SAN is needed. The
bundle includes a public fingerprint/expiry manifest, not private key data.
Keep **both CA private keys and the whole bundle offline**. Copy only:

| Destination | Bundle file → installed file |
| --- | --- |
| Pi, `/etc/hexapod-bridge/` | `pi-server.pem` → `pi-ip-san.pem`; `pi-server.key` → `pi-private-key.pem`; `pi-ca.pem` → `pi-ca.pem`; `control-ca.pem` → `linux-client-ca.pem` |
| Off-robot Linux/WSL control host | `control-client.pem`, `control-client.key`, `control-ca.pem`, `pi-ca.pem` |

Do not place the bundle under Git, commit private keys, copy a CA key to either
runtime host, or reuse the actuator identity for IMU observation. Protect
transfers and remove temporary transfer copies. The control-host key must be
owner-only; the Pi key must be owned by its dedicated service user. A changed
IP does not require reissuing a DNS-SAN certificate, but DNS resolution and
the listener interface must both point at the new address. In this WSL setup
`raspberrypi.local` did not resolve; a router-provided name did. Choose and
verify a stable robot name before creating production credentials.

### Stage the diagnostics-only Pi service

The package tool takes an explicit JSON manifest: `pi_dns`,
`listen_interface`, `serial_device` (exact `/dev/serial/by-id/...` path),
`listen_port`, and absolute file paths for `bridge_binary`, `pi_cert`,
`pi_key`, `pi_ca` and `control_ca`. An example with all fields is in
`deploy/diagnostics-manifest.example.json`. Transfer only the four selected
certificate/key files to the Pi, not the CA keys or whole bundle. The manifest
and Pi leaf key are operator-supplied; the package never invents an identity.
Resolve the DNS name from the control host, and verify the selected interface
on the Pi, before a live apply.

On the Pi, first rehearse against an empty staging directory:

```bash
python3 deploy/diagnostics_deploy.py plan --root /tmp/bridge-stage --manifest /secure/bridge-deploy.json
python3 deploy/diagnostics_deploy.py apply --root /tmp/bridge-stage --manifest /secure/bridge-deploy.json
python3 deploy/diagnostics_deploy.py verify --root /tmp/bridge-stage --manifest /secure/bridge-deploy.json
```

Create `/tmp/bridge-stage` first. For a live installation, review the plan,
then run the same tool as root with `--root /` and
`--confirm-live-diagnostics` for `apply`. It creates/verifies a non-login
`hexapod` service user, installs the binary, credentials, configuration and
diagnostics-only unit with checked modes and ownership, then reloads systemd.
It also installs the rollback tool and a manifest under
`/etc/hexapod-bridge/diagnostics-manifest.json`, so later verification does
not depend on a temporary build or transfer directory. It does **not**
enable or start the unit. Run `verify --root / --manifest
/etc/hexapod-bridge/diagnostics-manifest.json` afterward;
the service must be inactive during apply, verify and rollback. To undo only
the most recent deployment, use `rollback --root / --confirm-live-diagnostics`;
rollback refuses files modified since apply. Re-run `plan` before further
changes. The staged test covers repeat apply and rollback without touching the
real host.

Run the credential checker on the off-robot control host with `--role control`,
its `control-ca.pem` as issuer, `pi-ca.pem` as peer CA, and its own client
certificate/key. It rejects mismatched keys, wrong purpose/name, permissive
key permissions and certificates with less than 30 days remaining. The unit
repeats the Pi identity check via `ExecStartPre`.

Firewall policy remains an explicit gate, not an installer side effect: allow
TCP 9872 only from the selected control host, with no public port forwarding.
For the current Pi, `deploy/diagnostics-firewall.nft` is a separate, narrow
table: only `192.168.1.15` may reach TCP 9872; other ports, including SSH,
are untouched. Its dedicated unit and bridge drop-in are in `deploy/`. The
Pi's existing general nftables configuration would flush the ruleset, so do
not enable it merely to load this policy. On 2026-10-05 the dedicated rule
was installed, enabled, and tested with a positive read-only connection;
the bridge was stopped afterward. The control IP is DHCP-assigned, so a
change must fail closed and be reviewed before changing the rule. The
2026-10-05 direct WSL→Pi disagreement exceeded 100 ms despite a Windows
resync; a 2026-10-06 Windows/WSL time-service repair brought three 100-sample
current-session bounds below 4 ms. This does not establish a persistent bound
or remove the fresh-clock-check requirement. A diagnostics unit may
restart and rebind after an interface address change; an actuation-capable
service must not auto-restart or reuse an arm token.

The sample unit permits ttyACM devices only. Adjust that allowlist deliberately
if the actual Servo 2040 enumerates differently. Use the stable by-id path,
never whichever serial device appears first. Logs go to the journal with
authentication result, epoch, close reason and counters, never key contents.
The diagnostics process exits on USB loss; a *manually started* unit may
restart after 3 seconds. Each startup/disconnect imposes a 2.2-second Pico
owner-release quarantine. Missing credentials, bad clock/certificates, a busy
USB device and USB loss fail closed.

### Review-only async-drive unit (not installed)

`deploy/hexapod-pi-bridge-drive.service` and `deploy/drive.env.example` are
separate from the installed diagnostics package. The deployment tool does not
stage or install them. The drive template has no `[Install]` section and
`Restart=no`; it depends on the dedicated firewall unit, requires the existing
Pi certificate check, and refuses startup without a re-arm token file. Its
example clock uncertainty is `0`, which the bridge rejects. The bridge also
validates token ownership, contents and age when a drive session attempts to
arm, consumes it once, and exits after that session ends. These are software
interlocks, not a physical stop policy or permission for powered movement.

For now, review this template and run the deployment-package test against a
staging root only. **Do not copy the drive unit or environment file to the Pi,
create a live re-arm token, or start the service** until the supported-robot
safe-state and operator procedure have been approved. A future installation
must be a separate, explicit maintenance action, not an extension of the
diagnostics-only installer.

Rotate before the 30-day preflight cutoff: stop the unit, provision a new
offline bundle (or reissue the relevant leaf under the same protected CA),
replace the affected leaf and trust files as one maintenance action, check
fingerprints/expiry on both hosts, then repeat the read-only probe. A
compromised CA requires replacing its trust anchor and every affected leaf;
there is no deployed CRL/OCSP revocation path. Do not auto-renew or restart
an actuation-capable process. The one-use re-arm token exists for opt-in
async-drive tests; a separate manually initiated drive unit and an operational
clock-health startup procedure remain future work.

No bridge-generated stop packet is substituted for the Pico watchdog: the
current client has a 2-second host timeout. Its exact motor/relay safe state,
timing and supported-chassis consequences need physical fault tests. Linux
service supervision is not a real-time or independent emergency stop.

## Power and sensor hub boundary

Use a properly sized, regulated Pi logic supply. Pi USB may power the Servo
2040 **logic only** after its logic/servo-power isolation and backfeed paths
are verified. Keep the motor rail separately rated/protected. A Pi supply and
USB bus budget must include any powered sensors; do not assume the Pi's USB
ports can power servos. See the hardware campaign for manufacturer references.

This actuator daemon implements neither sensor drivers nor sensor ingress.
A [separate read-only IMU reader](#continuous-linuxpi-imu-reader) is now
host-tested; the [separate observe-only TLS path](../docs/IMU_OBSERVATION_PROTOCOL.md)
now supplies a server-host observer, visualiser and opt-in diagnostic shadow
estimate. A separate [MTF-02P reader](#mtf-02p-software-only-acquisition)
is host-tested but not physically qualified. LiDAR acquisition and **control**
estimator sensor ingress remain unimplemented.
Add independent
sensor transport with timestamps, sequence IDs, validity, frame/extrinsic
calibration, age limits and bounded queues. Large LiDAR packets must never
share the synchronous actuator request stream. Never fabricate an IMU or foot
sample inside a Pico ACK to hide a missing sensor. Sensor-process failure must
be distinguishable from actuator-link failure.

Track physical gates and the next sensor batch in
[HARDWARE_WIFI_BRIDGE_CAMPAIGN.md](../docs/HARDWARE_WIFI_BRIDGE_CAMPAIGN.md).

## Continuous Linux/Pi IMU reader

`tools/read_imu_linux.py` is a separate Python-standard-library process for
the Yahboom `7E 23` USB stream. It neither uses the actuator bridge nor sends
network messages. It opens the **explicit IMU** device receive-only at 115200,
8N1, disables echo/flow control and requests DTR/RTS low. Its descriptor denies
serial writes; it sends no query, configuration, calibration or reset packets.
Opening/configuring a USB serial adapter still involves host control requests;
physical DTR/RTS transients and firmware behavior need a real Pi bench check.
Never point it at the Servo 2040 or run it alongside a calibration helper.

From repo root on Linux/Pi OS, close other IMU serial tools and inspect device
identities with `ls -l /dev/serial/by-id/`. Use the verified IMU entry:

```bash
python3 hexapod-pi-bridge/tools/read_imu_linux.py \
  --serial-device /dev/serial/by-id/REPLACE_WITH_YOUR_IMU
```

This runs continuously until Ctrl+C/SIGTERM. It acquires an exclusive lock and
tty ownership, never scans for a different device, and retries the same path
after unplug/open failure. Locks exclude cooperating readers and subsequent
ordinary opens, not an already-open non-cooperating or privileged process.
A by-id path reduces enumeration mistakes; adapter IDs alone do not establish
the exact IMU model or a unique serial number. Confirm this on the actual Pi.
The reader is repo-run software; no sensor service is installed/enabled by
CMake or the actuator service templates. Use a dedicated sensor process/user
with serial permissions for any later supervised deployment.

| Option | Default / meaning |
|---|---|
| `--serial-device PATH` | Required absolute `/dev/serial/by-id/…` path; no automatic selection |
| `--allow-unstable-device` | Off; deliberate bench override for direct tty or simulated PTY paths |
| `--stale-after-ms N` | 200; allowed 1–60000; host receipt-age policy, **not a robot control deadline** |
| `--status-period-ms N` | 250; allowed 10–60000; heartbeat plus immediate state-change reporting at the next reader poll |
| `--reconnect-ms N` | 1000; allowed 10–60000; retry the same path after failure |
| `--queue-bytes N` | 65536; allowed 4096–1048576; bounded JSONL queue, plus at most one equally bounded in-flight record |
| `--expect-barometer` | Off; additionally require fresh `0x32` packets for stream freshness |
| `--duration-s N` | Omitted: continuous; optional finite duration in (0, 86400] for a bench run |
| `--help` | Print usage without opening a device |

Stdout is **acquisition JSONL**, schema 1, format `hexapod_imu_acquisition`.
It is not the Windows raw-capture format consumed by `yahboom_imu.py`.
Records are startup, connection, sample, invalid_frame, diagnostic or status.
Each carries a process-unique `stream_id`, reconnect `epoch`, increasing
`record_sequence`, host monotonic/Unix receipt times, device path,
`frame="sensor_unmapped"` and `qualified_for_control=false`.
Within an epoch, `frame_sequence` orders known checksummed frames. No sequence
or time is fabricated as coming from the sensor; channels arriving in one
read share host receipt time, not necessarily acquisition time. Wall-clock
changes do not affect age. Clocks are not mapped/synchronised to the server.

Raw `0x04`, quaternion `0x16`, Euler `0x26` and barometer `0x32` stay separate.
Known frames retain `wire_hex`, signed/raw fields and the bench decoder's SI
conversions. Non-unit quaternions are preserved, not normalised. Status gives
each channel's receipt age and disconnected/missing/invalid/fresh/stale state.
Stream freshness requires the first three channels (also barometer if opted
in); a version/status reply cannot refresh any of them. Fresh means recent,
structurally valid **host observation**, not correct axes, heading or control
qualification. Zero quaternions and non-finite payloads explicitly invalidate
their own channel; invalid values become JSON `null`, never NaN/Infinity.
Corrupt, unknown and ASCII diagnostic bytes do not refresh data. Silence
becomes stale without commands, resets or automatic recalibration. Invalid
state lasts until a valid replacement or reconnect, with its age still shown.

Reconnect clears partial packets and cached channel state before incrementing
the epoch. No old partial frame can join new bytes. Old queued records are
discarded at unplug; an already-writing old-epoch record may finish first.
Consumers must check stream/epoch/sequence **and recompute age at consumption**:
buffered samples may arrive late, and a queued "fresh" status is not fresh now.
The ≤50 ms polling interval is best-effort, not a real-time scheduling bound.

A separate writer prevents blocked logging from stalling acquisition. Overflow
drops oldest complete queued records; status exposes decoder counts, queue
sizes, dropped/epoch-discarded records and output errors. Sequence gaps make
loss visible. Broken stdout stops the process with exit 1 and releases serial.
SIGINT/SIGTERM/duration stops release serial and normally return 0 even if the device
was missing; **exit 0 is not a healthy-sensor verdict**. Output shutdown is
bounded/best-effort: a blocked sink may lose final records or leave a partial
last line. Drop counts are observations when emitted, not guaranteed final
totals. Status/connection events can also be dropped under sustained pressure.

Focused tests use simulated Linux serial devices, never the physical IMU:

```bash
ctest --test-dir hexapod-pi-bridge/build -R 'yahboom_imu_(decoder|reader)' --output-on-failure
```

Native Pi identity, USB ownership/unplug, modem-line behavior and sustained
25/50/100 Hz observations remain physical qualification work (currently
deferred). Separate observe-only transport/display is implemented below;
mounting and estimator integration remain open campaign gates. No sensor fields
are inserted into Pico acknowledgements.

## MTF-02P authenticated observation producer

`hexapod-mtf02p` is the C++ receive-only UART producer for the new independent
optical-flow side channel. It supports explicit Micolink and MSP-v2, bounds
parser storage, checks checksum/CRC, preserves raw statuses/quality, rejects
duplicate/reversed device time, and keeps range/flow acquisition ages separate.
It sends no sensor settings or actuator messages and never opens the Servo2040.
Existing Python bounded capture/settings/shadow tools remain available.

From repository root, build on Linux:

```bash
cmake -S hexapod-pi-bridge -B hexapod-pi-bridge/build-tests
cmake --build hexapod-pi-bridge/build-tests --target hexapod-mtf02p -j2
hexapod-pi-bridge/build-tests/hexapod-mtf02p
```

The last command is a dry run: no device or listener is opened.
When separately authorized on the Pi, first run the existing GPIO UART preflight
and ensure no other reader owns the port. The producer takes an exclusive
cooperative lock, opens the explicitly named tty receive-only at115200 8N1,
and never scans ports. UART electrical/mux review is asserted, not automated.
Opening/configuring a tty may affect modem lines even without transmitting.

Example bounded sensor-only launch from repository root on the Pi:

```bash
hexapod-pi-bridge/build-tests/hexapod-mtf02p --serve \
  --confirm-uart-reviewed --serial-device /dev/ttyAMA0 --protocol micolink \
  --listen PI_EXPLICIT_IPV4 --port 9875 \
  --ca-file /PRIVATE/flow-client-ca.pem --server-cert /PRIVATE/flow-server.pem \
  --server-key /PRIVATE/flow-server.key --duration-s 30
```

Use the recorded actual output protocol; no SET or auto-detection is performed.
Device paths are explicit `/dev/ttyAMA0` or `/dev/serial/by-id/...`.
Default duration30 s, bounded duration1..600 s. Explicit `--continuous` supports
a future managed service, but no service is installed/enabled by this batch.
Private key must be an owner-only regular file owned by the process user.
Only mutually authenticated peers can subscribe; source-cache streaming is
latest-value, bounded and does not queue old observations. Source silence
expires range and flow independently. Keep firewall provisioning separate;
the sonar9874 or motor-port allowance does not authorize flow9875.

The server's [observation flags](../hexapod-server/README.md#optical-flow-observation-opt-in)
and visualiser label these values unqualified. Micolink scaling is a candidate,
not body velocity; MSP motion stays raw. No physical qualification or estimator
promotion follows from the stream being readable.
`--test-pty` is a bounded, /dev/pts-only software-test route, never a physical
UART fallback. Tests exercise the actual C++ reader via PTYs, without hardware.
See the [campaign](../docs/OPTICAL_FLOW_INTEGRATION_CAMPAIGN.md).

## MTF-02P software-only acquisition

`tools/mtf02p.py` decodes MicoAir's published Micolink `0x51` range/optical-flow
packet (20-byte little-endian payload, additive checksum). It preserves raw
strength, precision, distance/flow status and quality fields. The derived
`velocity_candidate_sensor_mps` applies the published height scaling to the
raw flow X/Y values; it is **not body velocity**, and no status code, sensor
orientation, sign, tilt/rotation compensation or uncertainty is assumed.
`frame="sensor_unmapped"` and `qualified_for_control=false` are fixed on every
record. Range zero, the 20 mm dead zone, flow below 80 mm, zero quality,
duplicate/reversed sensor time, and stale host receipt cannot become a valid
control observation. Reversed time latches until a new connection epoch.

`tools/read_mtf02p_linux.py` is a separate, read-only Linux capture process;
it never calls the actuator bridge, sends network traffic or configures the
module. It opens only an explicitly named device at 115200 8N1 and writes
bounded local JSONL with host receipt time, sensor milliseconds, stream/epoch/
sequence IDs, decoder counters and freshness. It does not scan ports. On a
Micolink output, use:

```bash
python3 hexapod-pi-bridge/tools/read_mtf02p_linux.py \
  --serial-device /dev/serial/by-id/REPLACE_WITH_YOUR_MTF02P \
  --duration-s 30 > mtf02p-bench.jsonl
```

For the selected **Pi 5 GPIO14/15 UART0** pair, there is a separate,
disabled-by-default route. The reviewed
[`config.txt` excerpt](deploy/mtf02p-uart0-pi5.config.txt.example) is an example,
not an installer: apply `dtoverlay=uart0-pi5` to the correct Pi 5 section only
when ready, disable serial login/console on that UART, then reboot. On Pi 5,
`/dev/serial0` can name the separate debug header; this mode deliberately uses
`/dev/ttyAMA0` and checks the **running** GPIO14=TXD0 / GPIO15=RXD0 mux,
readable character device, kernel command line and inactive serial getty.
From the repository root **on the Pi**, once its UART is configured:

```bash
python3 hexapod-pi-bridge/tools/check_mtf02p_gpio_uart0.py
python3 hexapod-pi-bridge/tools/read_mtf02p_linux.py \
  --pi5-gpio-uart0 --include-raw-chunks --duration-s 30 > mtf02p-bench.jsonl
```

The wired module inspected on 2026-10-07 emits **MSP v2**, not Micolink:
`$X<` packets `0x1F01` (range, 5-byte payload) and `0x1F02` (flow, 9-byte
payload). Use `--protocol msp-v2` for this unchanged sensor setting. The
receive-only decoder checks CRC-8 and preserves range quality, distance in
millimetres, flow quality and raw X/Y motion. MSP has no sensor timestamp;
only host receipt freshness is available. No velocity is calculated or
qualified from MSP motion. A short Pi read decoded both packet types with
zero CRC errors; a longer 10-second capture had 481 range and 481 flow packets,
about 48 Hz per kind, no parser errors, range 64–66 mm and flow quality 65–68.
The earlier short raw capture also contained 16383 mm. This off-robot placement
is below the module's 80 mm optical-flow working-distance minimum, so the
flow data cannot qualify velocity. A controlled motion and target-distance
test remains necessary. The
UART overlay was enabled *at runtime* with `dtoverlay uart0-pi5`, then removed
after capture; GPIO14/15 returned to inputs and `/dev/ttyAMA0` disappeared.
No persistent boot setting, bridge service or sensor-to-control path was enabled.

```bash
python3 hexapod-pi-bridge/tools/read_mtf02p_linux.py \
  --pi5-gpio-uart0 --protocol msp-v2 --duration-s 10
```

The check only establishes whether the selected OS port is ready to open. It
does not open the tty, change boot settings, verify wiring or voltage, detect
the module, or qualify flow for control. The reader repeats the check before
opening `/dev/ttyAMA0`; a failed check exits instead of trying another port.
The module uses a 5 V supply, while Pi GPIO UART inputs are **3.3 V only**:
verify its TX voltage or provide appropriate level shifting before connecting
sensor TX to GPIO15 (header pin 10). Its output protocol and mounting remain
unknown. The read-only capture does not require connecting Pi TX GPIO14.
Raspberry Pi's [UART configuration](https://www.raspberrypi.com/documentation/computers/configuration.html)
and [Pi 5 overlay reference](https://raw.githubusercontent.com/raspberrypi/firmware/master/boot/overlays/README)
describe the board-specific routing.

Each decoded sample retains its exact checksummed `wire_hex`. To identify an
unknown selected output protocol, add `--include-raw-chunks`; that opt-in also
records bytes the Micolink parser cannot decode. Capture files may be large
and should not be committed without review.
For an offline diagnostic summary of an existing capture (including one with
no decoded Micolink frames), run from the repository root:

```bash
python3 hexapod-pi-bridge/tools/analyze_mtf02p_capture.py mtf02p-bench.jsonl
```

The analyser checks stream/epoch/record ordering and reports observed sensor
cadence, gaps, range, flow quality, invalid samples and parser counts. For
MSP it reports per-kind **host receipt** cadence, never a fabricated sensor
clock or velocity. It has
no pass thresholds and never produces a control-qualified measurement.

Use `--allow-unstable-device` only for a deliberate nonstandard tty/PTY bench;
the selected Pi 5 UART0 path has its own checked option. The reader sends no serial bytes, but
opening a real serial controller can still affect modem lines; inspect wiring
and electrical levels first. The module also offers MAVLink output and a
protocol-selection jumper, so a silent reader set to the wrong protocol is
**not** evidence of a dead sensor. The reader cannot change its output format.
No service is installed or enabled.

Software-only regression:

```bash
python3 hexapod-pi-bridge/tests/test_mtf02p.py
python3 hexapod-pi-bridge/tests/test_mtf02p_msp.py
python3 hexapod-pi-bridge/tests/test_mtf02p_reader.py
python3 hexapod-pi-bridge/tests/test_mtf02p_gpio_preflight.py
python3 hexapod-pi-bridge/tests/test_mtf02p_capture_analysis.py
```

Before estimator use: record actual output protocol and rate, qualify the
mounting transform and signs with controlled translations/rotations, determine
status/quality semantics and flow uncertainty, measure gyro compensation and
timestamp delay, then fault-test unplug, gaps, stale data and low-texture or
out-of-range surfaces. Keep this observation separate from actuator bus health.
Sources: [MTF-02P specifications](https://micoair.com/optical_range_sensor_mtf-02p/),
[MicoAir Micolink decoder reference](https://micoair.com/docs/decoding-micolink-messages-from-mtf-01/),
and [Betaflight's MSP range/flow payload definitions](https://github.com/betaflight/betaflight/blob/master/src/main/drivers/rangefinder/rangefinder_lidarmt.c).

### Separate, bounded MTF-02 settings read

`tools/query_mtf02p_settings.py` is **not** the receive-only reader. It can
transmit only the official MicoAssistant host heartbeat and `GET_PARAMS_1`.
There is no SET/reset/calibration/arbitrary-command interface. Default is
dry-run, which opens no device. Execution requires a fresh MTF-02-family
identity before its single settings request, preflighted Pi 5 UART0,
inactive bridge services, and an exclusive tty; the exchange lasts 7 seconds
and restores terminal settings. The only alternate port option is a test PTY.

**AUTO can change output format in response to a heartbeat without any
settings write.** Do not query while a control/acquisition service is using
this sensor, and do not assume its former format resumes when queries stop.
On 2026-10-11 the unit read back AUTO, switched MSP → MicoLink, and continued
MicoLink through a subsequent 30 s passive capture. Its range remained
149..151 mm (150 median) at an operator-measured 185 mm window height in
both formats. Further passive captures must presently select `--protocol
micolink`; this is a host decoder choice, not a device setting change.
Power-cycle persistence has not been tested. Existing readers are unchanged
and do not negotiate protocols or silently switch format.

From the repository root, software-only preview and regression:

```bash
python3 hexapod-pi-bridge/tools/query_mtf02p_settings.py
python3 hexapod-pi-bridge/tests/test_mtf02p_settings_query.py
```

Only during a deliberate sensor-maintenance session on the Pi, with UART0
already routed and other users stopped:

```bash
python3 hexapod-pi-bridge/tools/query_mtf02p_settings.py --execute-read-query
```

The tool does not enable an overlay, change baud persistently, restart
devices/services, or open the Pico. Its JSON retains sent/received bytes,
identity, raw settings/extensions and dual-format pre/query/post range
statistics. A timeout does not justify a SET or protocol change. Parallel
decoder noise counters include the *other* valid format, not just corruption.
The reviewed settings expose **flow** scaling, not a range-offset adjustment;
unparsed extension bytes are retained without invented meanings. See the
[settings audit](../docs/HARDWARE_IMU_CAMPAIGN.md#mtf-02-settingsidentity-read-and-auto-negotiation--2026-10-11)
and the [official assistant](https://micoair.cn/assistant/).

### Explicit experimental range compensation — offline only

The mounted unit's 2026-10-11 comparisons show a dominant under-reading,
not a demonstrated host decoding error. No range-offset command was found
in the reviewed manufacturer settings/UI. A separate
`tools/mtf02p_range_calibration.py` implements **offset-only, unit-gain** shadow
compensation. No reader, bridge, service, wire protocol, raw flow scaling or
estimator default changes. It never opens a serial/network interface.

From repo root, replay a saved capture with the reviewed experimental profile:

```bash
python3 hexapod-pi-bridge/tools/analyze_mtf02p_range_shadow.py \
  hexapod-pi-bridge/captures/white-paper-block73-stationary-20261011-01/mtf02p.jsonl \
  --profile docs/testing-baselines/hardware/mtf-range-shadow-profile-2026-10-11.json \
  --sensor-label mtf02p-installed-20261011 \
  --mount-id downward-mounted-post-restart-20261011 \
  --firmware-version 1.1.0
```

The capture is an existing, bounded regular JSONL file, not a tty/pipe. Output
is a separate JSON report with raw/corrected beam-range statistics, coverage,
epochs, capture/profile hashes and limitations. The source bytes stay intact.
The library's `shadow()` returns an additional diagnostic field, not a
replacement acquisition record. All results remain `qualified_for_control=false`.

The profile retains the earlier **+35 mm** candidate, only within observed
raw **63..151 mm** (approximate physical references110..185 mm). There is no
extrapolation, per-surface adjustment or inferred scale. Zero, implausible,
invalid-time and non-range records cannot be rescued by adding the offset;
out-of-domain readings are explicitly withheld. The raw80 mm flow floor,
velocity candidates and unknown status semantics remain untouched. Corrected
beam distance is not chassis height and has no established body transform.

Required sensor/mount/version arguments assert an **operator association**;
they are not live identity verification. `/dev/ttyAMA0` is not a unique sensor
ID. Changed context/device, unsupported schema, duplicate JSON keys, non-finite
values, malformed provenance and changed evidence hashes are rejected. The
profile records a20 mm engineering allowance: not measured uncertainty, a
confidence interval or a manufacturer accuracy guarantee. Moving/replacing
the sensor, changing its settings, or leaving the measured domain invalidates
the association; do not silently reuse this profile.

Seven recorded sessions replay with median discrepancies0..11 mm. That is
supporting evidence, **not independent control qualification**: reference
uncertainty/reflectance/temperature are unknown and the wood sessions informed
the original candidate. See the
[research and decision](../docs/HARDWARE_IMU_CAMPAIGN.md#mtf-range-calibration-research-and-bounded-shadow-solution--2026-10-11)
and [machine-readable replay](../docs/testing-baselines/hardware/mtf-range-shadow-replay-2026-10-11.json).
Run `python3 hexapod-pi-bridge/tests/test_mtf02p_range_shadow.py` for software-only
tests. No firmware update, undocumented calibration command or robot movement
is part of this workflow.

## HC-SR04 downward range observer (C++)

`hexapod-hcsr04` is a **standalone C++17 Linux diagnostic**, not part of the
servo bridge transaction. An explicit mutual-TLS observation mode can now
feed server telemetry; it does not feed an estimator or actuator path.
It uses the Linux GPIO character-device **v2** ABI
directly: no Python GPIO package, pigpio daemon, memory-mapped registers or
libgpiod version dependency. Linux headers exposing that ABI and a supporting
kernel are required (Pi 5 kernels support it). It has no actuator or estimator
interface. Local capture has no network listener; only `--serve` opens the
separate diagnostic listener. No service starts it automatically.

As-tested wiring on the Pi 5 40-pin header (Trigger idle correction pending):

| Function | BCM GPIO / physical pin | Connection |
| --- | --- | --- |
| Trigger | GPIO17 / **11** | Pi → converter LV1 ↔ HV1 → HC-SR04 Trig |
| Echo | GPIO27 / **13** | HC-SR04 Echo → converter HV2 ↔ LV2 → Pi |
| Converter LV reference |3.3 V / **1**| Converter low-voltage reference |
| Sensor VCC + converter HV reference |5 V / **2**| Pi5 V, not switched servo rail |
| Common ground |GND / **6**| Pi, converter and sensor grounds |

The user identified the [Botland MOD-08590 eight-channel converter](https://botland.store/voltage-converters/8590-8-channel-bi-directional-logic-level-converter-5904422336660.html),
specified for3.3↔5 V with VCCA at3.3 V, VCCB at5 V and shared ground.
Its product photograph shows discrete channel components, but no schematic,
transistor identity or resistor values are supplied. Do not substitute another
converter's schematic or assume a particular pull-up value. The as-tested
Trigger path reads HIGH when GPIO17 is released, despite an internal pulldown.
Never connect a standard HC-SR04's5 V Echo directly to Pi GPIO. Make wiring
changes with power removed. GPIO14/15 remain reserved for MTF UART0; GPIO2/3
and SPI0 pins are untouched. Do not enable UART0 CTS/RTS on GPIO16/17 or
another peripheral overlay using the selected HC-SR04 pins.

From repo root on Linux/WSL, **software only**:

```bash
cmake -S hexapod-pi-bridge -B hexapod-pi-bridge/build-tests
cmake --build hexapod-pi-bridge/build-tests --target hexapod-hcsr04 test_hcsr04 -j2
ctest --test-dir hexapod-pi-bridge/build-tests -R '^hcsr04_' --output-on-failure
hexapod-pi-bridge/build-tests/hexapod-hcsr04
```

Default is a JSON **dry-run plan**, opening no hardware, even if options
are supplied. `--help` likewise opens nothing. The executable accepts fixed
GPIO17/27 only, not arbitrary pin overrides. Duration defaults to30 s,
bounded1..300 s; ping period defaults to100 ms, bounded100..1000 ms. The
sound-speed assumption defaults to343 m/s and can be explicitly supplied
with `--sound-speed-mps` (300..370); it is not calibrated automatically using
the IMU's temperature, which may differ from ambient air temperature.

Later **on the Pi**, metadata-only preflight (no line request or pulse):

```bash
hexapod-pi-bridge/build-tests/hexapod-hcsr04 --preflight
```

This requires the Pi5 model, finds the unique accessible controller labelled
`pinctrl-rp1`, resolves line names `GPIO17`/`GPIO27`, and rejects used,
output-configured, inverted, absent or ambiguous lines. It does not assume
`gpiochip0` versus `gpiochip4`. Automatic discovery skips compatibility
symlinks (the tested Pi exposes `gpiochip4 -> gpiochip0`) to inspect each real
device once. An explicit `--gpio-chip /dev/gpiochipN` must name a real node,
not a symlink, and can
disambiguate the controller, but must still pass label/name checks. Metadata
or permission failures stop preflight; it does not alter mux/overlays or
claim wiring is correct. Pins are rechecked before an exclusive line request.

Only after mounting/wiring/levels are confirmed, a later observation capture:

```bash
hexapod-pi-bridge/build-tests/hexapod-hcsr04 \
  --capture --confirm-level-converter --duration-s 30 > /path/to/NEW-CAPTURE.jsonl
```

Choose a new output filename; shell redirection can overwrite an existing
file. The confirmation is an operator assertion, not an electrical check.
This command ran on2026-10-12 for an operator-confirmed temporary **ceiling**
test at210 mm; it has not been validated as a mounted downward floor source.
It emits acoustic triggers,
but no servo target/enable/relay command. Mounting and physical tests remain
pending for the permanent mounting. Do not run it merely because software tests passed.

Capture requests TRIG initially LOW and ECHO as both-edge input. Echo width
comes from **kernel CLOCK_MONOTONIC edge timestamps**, not Python/C++ polling
latency; these are interrupt timestamps, not a guarantee of hardware capture
precision. The command holds TRIG for at least20 µs; command duration above
1 ms is rejected. Echo acquisition times out after30 ms. Sampling never
catches up with a burst after a slow logger. Signal/error unwinding attempts
TRIG LOW, then both lines input with pulldown before releasing ownership.
Cleanup failures are explicit; SIGKILL/power loss cannot guarantee software
cleanup. **On the tested converter, GPIO17 reads HIGH after release**, despite
input/pulldown configuration; a converter pull-up is suspected but unverified.
Do not interpret the successful LOW-before-release ioctl as proof TRIG remains
electrically LOW afterward. Review an appropriate hardware idle-low default
with the actual converter before permanent deployment. Hardware defaults and
actual waveform quality still need validation.

JSONL records retain stream/boot identity, sequence/epoch, host receipt in
monotonic and Unix nanoseconds, trigger-command bounds, raw rise/fall events,
event sequence numbers, pulse width and assumed sound speed. Valid pulse
widths produce **beam distance**, not chassis height. Summary includes
plausible/fault counts and min/median/max beam range. All records remain
`sensor_unmapped`, `qualified_for_control=false`; `timing_qualified=false`.
No echo, missing fall, stuck-high input, stale/order/lost edges, late delivery,
bad trigger timing and out-of-nominal20 mm..4 m range produce explicit faults
with **null distance**, never the last good height or a fabricated zero.
No filtering, bias calibration, covariance or temperature accuracy is claimed.

Capture now holds TRIG LOW for one configured period (100 ms by default)
after ownership acquisition, then drains/preserves any handover ECHO events
in a separate **`record="settling"`**, sample sequence0, null-distance record.
Actual samples begin at sequence1. Unsolicited startup events are never
silently discarded or mixed with requested pulses; event counters continue
across settling. Stuck HIGH, lost/order/future events or excessive startup
noise stop acquisition. This is a startup guard, **not** a physical idle-low
fix or proof of the original short reading's cause. The requested duration
includes settling, so short captures have fewer actual pings.

A separate opt-in wiring diagnostic on the Pi:

```bash
hexapod-pi-bridge/build-tests/hexapod-hcsr04 --idle-check --confirm-level-converter
```

It requests only17/27, alternates TRIG **output LOW ↔ input/pulldown** four
times (100 ms each), records GPIO logical levels and incidental ECHO events,
then cleans up. It never deliberately sets HIGH, but external pull-ups can
raise TRIG in input mode and initiate an acoustic measurement on a transition.
It is not an analog voltage/resistance measurement. No actuator/service or
boot configuration is changed. On2026-10-12 this reproduced LOW when driven
and HIGH when released, with unsolicited ECHO pulses on handover. The first
probe exposed a cleanup bug (SET_VALUES on an input); cleanup now explicitly
reconfigures TRIG output LOW before returning both lines to input. The
corrected probe succeeds, but the final **released pin remains HIGH**.
Do not confuse the startup/cleanup software fixes with electrical correction.
See [follow-up evidence](../docs/HARDWARE_IMU_CAMPAIGN.md#hc-sr04-trigger-idle-follow-up--2026-10-12).

**Current operator decision:** keep the existing converter wiring for
supervised diagnostic development. The reader actively drives Trigger LOW
between requested pings and retains the logged startup-settling guard.
The internal input pulldown alone did not overcome the external HIGH bias.
This temporary route does not qualify sonar for control or guarantee idle
LOW after ownership release, process failure or reboot. Do not install an
automatic service or change boot GPIO configuration to conceal that boundary.
Next software checks exercise startup cancellation, invalid timestamps/counters
and excessive noise without opening hardware. Further live captures require
confirmation that the sensor/target setup is still suitable.

**Deferred recommended physical correction, not yet applied:** with Pi/sensor power
removed, disconnect **both ends** of the converter channel used for Trigger
(GPIO17-side and HC-SR04 Trig-side). Connect GPIO17 / physical11 directly to
HC-SR04 Trig, and add a10 kΩ resistor from that direct Trigger net to common
ground. Leave Echo through its existing separate converter channel, and leave
VCCA3.3 V / VCCB5 V / common ground unchanged. Disconnecting only one end
would leave a converter pull-up attached to the Trigger net. The external
pulldown gives an idle default when the GPIO is not driven; it adds only
0.33 mA of resistive load to a3.3 V HIGH. This is not a guessed strong pulldown
against an unidentified translator circuit.

[Adafruit's HC-SR04 pinout](https://learn.adafruit.com/ultrasonic-sonar-distance-sensors/pinouts)
specifies3 V or5 V Trigger input and5 V Echo output. Verify this sensor's
response after rewiring rather than assume every clone is identical. If it
does not respond reliably to3.3 V, stop and use a documented directional
3.3→5 V buffer with a defined idle-LOW output; never feed5 V to Pi GPIO.
After operator confirmation, repeat metadata preflight and `--idle-check`:
both output-LOW and released-input phases should read LOW, with no unsolicited
ECHO pulse. Then repeat stationary startup/range captures, check release idle
again, and later check a genuine sensor power cycle. A logical LOW readout is
not a waveform or voltage-margin qualification. The logged startup guard
remains enabled. No boot overlay, always-running GPIO owner or automatic
service is added to mask this hardware default.

Before comparing with MTF: measure **both** optical/acoustic origins and
mounting offsets, verify the same local ground plane and unobstructed gait
footprints, check IMU tilt, timing and surface behaviour. Ultrasound's broader
beam and soft/angled-target failures differ from optical errors; it is a
cross-check, not automatic ground truth. No automatic MTF-offset adaptation
or fusion/control authority has been added.

Sources: [HC-SR04 datasheet](https://cdn.sparkfun.com/datasheets/Sensors/Proximity/HCSR04.pdf),
[Pi GPIO levels](https://www.raspberrypi.com/documentation/computers/raspberry-pi.html#gpio),
[Linux GPIO v2 edge timestamps](https://docs.kernel.org/userspace-api/gpio/gpio-v2-line-event-read.html),
[RP1 pin names](https://github.com/raspberrypi/linux/blob/rpi-6.18.y/arch/arm64/boot/dts/broadcom/bcm2712-rpi-5-b.dts),
[acoustic target limits](https://maxbotix.com/blogs/product-page/target-acoustics).
Campaign/status: [HC-SR04 batch](../docs/HARDWARE_IMU_CAMPAIGN.md#hc-sr04-downward-range--cpp-software-preparation-2026-10-12).
First Pi/ceiling findings: [capture report](../docs/HARDWARE_IMU_CAMPAIGN.md#hc-sr04-first-pi-capture--temporary-ceiling-reference-2026-10-12).
Guarded60 s follow-up: [results and remaining limits](../docs/HARDWARE_IMU_CAMPAIGN.md#hc-sr04-guarded-longer-capture--2026-10-12).
Warm restart / SIGTERM stop / moderate CPU-load checks:
[results and boundaries](../docs/HARDWARE_IMU_CAMPAIGN.md#hc-sr04-warm-restart-controlled-stop-and-cpu-load--2026-10-12).
New downward mount initially read~79 mm against an approximate174 mm wood
reference. After increasing support clearance, median is176.46 mm; this
strongly supports earlier obstacle detection. Operator clarified that174 mm
was measured to the external shield; an unmeasured acoustic recess could
explain the small remaining difference. No2.5 mm offset is assumed or applied.
Exact acoustic/body-frame origin qualification remains pending.
Do not interpret a stable pulse as valid ground height
or apply an offset to rescue a wrong-target reading.
[Mounted-reference findings](../docs/HARDWARE_IMU_CAMPAIGN.md#hc-sr04-newly-mounted-ground-reference--2026-10-12).
[Support-clearance follow-up](../docs/HARDWARE_IMU_CAMPAIGN.md#hc-sr04-increased-support-clearance--2026-10-12).

### Sonar to server telemetry (explicit opt-in)

This C++ path is separate from motor commands and the USB bridge. The Pi
keeps one latest observation while a separate network thread answers bounded
requests. TLS/network waits never run on the GPIO acquisition or robot bus
thread. Default local capture/dry-run behaviour is unchanged. A separate
`/usr/local/bin/hexapod-hcsr04` was installed for bounded live trials using
the existing reviewed certificates. No automatic sonar service was installed;
the temporary port9874 trial firewall rule was removed afterward.

After reviewing credentials/firewall and confirming stationary sensor wiring,
**on the Pi**, from repo root (example paths must be replaced):

```bash
hexapod-pi-bridge/build-tests/hexapod-hcsr04 \
  --serve --confirm-level-converter --duration-s 300 \
  --listen 192.168.1.21 --port 9874 \
  --ca-file CA.pem --server-cert PI-CERT.pem --server-key PI-KEY.pem
```

This is a bounded diagnostic run (default30 s, maximum300 s), not an
automatic service. It emits sonar triggers and retains the same raw JSONL
and startup guard. It never opens Pico USB or commands servos/relay. The
listener must bind an explicit local IPv4; default port9874. Private key
must be a regular file owned by the process user, with no group/other access.
TLS1.2 or newer and a client certificate signed by the configured CA are
mandatory. The listener accepts one active diagnostic client. Do not expose
it generally: the existing motor-bridge firewall does **not** automatically
permit this new port. Preserve the reviewed allowlist/fail-closed policy.

The [server observation flags](../hexapod-server/README.md#sonar-observation-telemetry-opt-in)
can be used independently of USB/Wi-Fi motor transport and in software sim.
They authenticate the Pi certificate against the requested DNS name/IP.
No reconnect happens after a failed session; restart the observation-enabled
server explicitly after fixing connectivity. A source disconnect cannot
become a bus fault or revive the last range as fresh.

The same `--serve` listener also supports the explicit server option
`--sonar-mode stream` (poll remains the server default). HXS1 kind3 carries
periodic freshness fences; kind4 pushes the latest cache at100 ms intervals
tagged with the latest received fence. No request must finish before the next
fence. Unsupported kinds, non-increasing client fences and in-session mode
changes reject the connection; no silent fallback. The GPIO reader and motor
bridge remain independent. One frozen in-flight write plus the latest cache
avoids an application backlog; TCP can still delay already-enqueued bytes.
Server age validation remains mandatory, with the same300 ms usable-data limit.

`HEXAPOD_SONAR_TRACE=1` adds per-fence JSON to stderr with source receipt/write
times, write duration, and TCP RTT/unacknowledged/retransmission counters. No
keys or credentials are logged. Source TLS transfers remain bounded at200 ms.
TLS1.3 ticket issuance is explicitly zero; disabling the older ticket option
alone is not sufficient ([OpenSSL documentation](https://docs.openssl.org/3.0/man3/SSL_CTX_set_num_tickets/)).

The server uses a2 s initial connection budget and1 s diagnostic reply budget,
but the freshness limit remains300 ms: late valid replies are stale/null.
The source still bounds active TLS transfers at200 ms and handshakes at1 s.
Accepted sockets use TCP_NODELAY; TLS readers account for buffered records
even when no decrypted application bytes are yet pending. These correctness
changes alone did not eliminate the live Wi-Fi stalls.

`deploy/sonar-bench-firewall.nft` is a temporary, explicit allowlist example
for port9874 from192.168.1.15 only. Verify the current approved Windows address
before validating/loading it; DHCP changes must fail closed. It is not
automatically installed and does not change the existing motor/SSH rules.
Once the listener is stopped, remove only its `inet hexapod_sonar_bench` table.

A30 s power-saving-OFF trial reached the final source sample, unlike the
earlier ON trial, but p95 RTT remained351 ms with stale intervals. Power saving
was restored to ON. Wireless freshness is not qualified; no permanent network
setting change or sensor-control promotion follows from this comparison.
See the [live campaign](../docs/HARDWARE_IMU_CAMPAIGN.md#hc-sr04-live-server-link-and-wi-fi-comparison--2026-10-12).

Wire protocol `HXS1` / version1 is distinct from Pico and async motor framing:
16-byte nonce query,80-byte fixed response, explicit source stream/sequence,
status, host-receipt age, pulse ns, metres and assumed sound speed. Unknown
versions/flags/statuses, replayed nonces, oversized/malformed/non-finite or
pulse/range-inconsistent messages are rejected. The source stream is stable
for a reader run; new source sessions require an explicit client restart.
Faults carry no distance/pulse. Source records are never silently filtered.

Server UDP control-step telemetry gains `sonar_observation` **only when
enabled**: `health`, `source_status`, `source_stream`, `sample_sequence`,
`fresh`, `age_upper_us`, request RTT, beam metres and pulse ns. Freshness is
an observation policy of300 ms, not a control lease. Age conservatively adds
source-host time since reader receipt, the entire query round trip, and time
since response at the server. It does **not** establish physical acquisition
time or require synchronized host clocks (TLS certificate validity still
requires sane wall clocks). Repeated sample sequences cannot renew freshness.
Stale, waiting, fault, stopped, disconnected and protocol-error states emit
null distance/pulse, not zero or cached usable height. Every record remains
`frame=sensor_unmapped`, `qualified_for_control=false`, `timing_qualified=false`.
The readings are not chassis height, confirmed floor range or MTF calibration.
No visualiser sonar widget is added in this batch; this exposes telemetry data.

Software checks from repo root:

```bash
ctest --test-dir hexapod-pi-bridge/build-tests -R 'hcsr04|sonar_observation' --output-on-failure
ctest --test-dir hexapod-server/build-tests \
  -R 'sonar_tls_telemetry|telemetry_json_serialization|cli_mode_selection' --output-on-failure
```

TLS tests use disposable loopback certificates and a test-only synthetic
source, then run the actual server in `config.sim.txt` and check emitted UDP
fresh/fault/disconnected observations. They never open GPIO or hardware serial.

## Rail-off contact-switch census (replacement Servo 2040)

`tools/probe_pico_contacts_rail_off.py` is a separate read-only Pico diagnostic.
It requires the current firmware's safe-boot capability, 18 disabled servo
outputs and rail voltage below 0.5 V before reading any of the six sensor
voltages. Each sample rechecks outputs and rail. It sends only `HELLO`,
`GET_SERVOS_ENABLED`, `GET_FULL_HARDWARE_STATE` and six `GET_SENSOR` requests;
it never sends targets, relay, enable or calibration commands. JSONL includes
both firmware contact bits and raw sensor voltages. A switch changing during
the scan is explicitly marked incoherent. Sensor indices are **not** assumed
to match the physical feet until each switch is pressed individually.

Do not run this against the replacement board until its safe-boot firmware is
installed, the servo power cutoff is physically **OFF**, and the robot is
safely supported. The replacement board was flashed on 2026-10-07 and appeared
as Pico USB CDC. Rail-off preflight passed: 18 outputs disabled, safe-boot
capability present and measured rail about 0.06 V. An initial untouched run
showed index 5 high; the user subsequently found and corrected two swapped
switch wires that caused Pico resets on pressing. A repeat 60-second read then
completed 600 samples without reset: pressing connectors 1–6 in order raised
only indices 0–5 respectively to 3.270–3.299 V, with released channels at
most 0.031 V. One switch release fell within a scan and was marked incoherent;
the other 599 samples were coherent. The rail-off reading briefly peaked at
0.322 V and returned to 0.060 V after the run, with zero reported current;
the transient remains unexplained. The owner confirmed connectors 1–6 carry
R3, L3, R2, L2, R1, L1 respectively. This matches the firmware sensor indices
0–5 and server `LegID`/geometry order without permutation. Loaded contact
behavior remains untested. From repo root
on the Pi use its unique Servo 2040 by-id path:

```bash
python3 hexapod-pi-bridge/tools/probe_pico_contacts_rail_off.py \
  --serial-device /dev/serial/by-id/REPLACE_WITH_SERVO2040 \
  --duration-s 20 > contact-switches.jsonl
```

Press and release one switch at a time without moving the robot. Confirm each
physical foot changes exactly one expected index, that the voltage crosses the
firmware's 1.0 V threshold cleanly, and that the unpressed channels remain
quiet. This does not qualify contact sensing under loaded gait, nor authorize
servo power. The host-only test is `python3
hexapod-pi-bridge/tests/test_pico_contacts_rail_off.py`.

### Rail-off ADC-mux settling check

`tools/probe_pico_adc_mux_rail_off.py` compares the rail voltage in a
`GET_FULL_HARDWARE_STATE` scan (sensor 6 is immediately followed by voltage
inside firmware) with three separate `GET_VOLTAGE` requests. It requires the
same safe-boot, disabled-output and <0.5 V rail checks as the contact probe;
it sends no relay or servo commands. The mux library waits 10 µs after each
channel selection, but the current firmware neither discards a first ADC
conversion nor averages multiple samples. A host-side pause cannot change the
within-packet mux timing; the separate voltage reads are a comparison, not a
firmware-settling fix.

The 2026-10-07 stationary rail-off baseline (20 cycles, switch released)
measured about 0.06 V. The largest full-state-versus-third-read difference
was 0.0115 V. A follow-up 250-cycle, 100 ms test held connector 5 / R1
(`--sensor-index 4`) for 119 scans. Its full-state and standalone rail reads
both stayed at or below 0.069 V; their largest difference was again 0.0115 V.
No 0.322 V excursion recurred. The final independent preflight reported all
18 outputs disabled, 0.066 V, and zero current. This evidence does not support
a repeatable mux-settling failure, so firmware timing is unchanged. The earlier
slowly decaying excursion remains unexplained; this rail-off readout alone
cannot distinguish a floating sense node from a real rail transient.

To repeat the comparison, keep the servo rail physically off and robot
supported:

```bash
python3 hexapod-pi-bridge/tools/probe_pico_adc_mux_rail_off.py \
  --serial-device /dev/serial/by-id/REPLACE_WITH_SERVO2040 \
  --sensor-index 4 --cycles 200 --period-ms 100 --summary-only
```

Host-only safety tests: `python3
hexapod-pi-bridge/tests/test_pico_adc_mux_rail_off.py`.

### Supported relay-only observation (no servo PWM)

`tools/bench_relay_only_supported.py` is an explicitly manual direct-USB
diagnostic, not part of the bridge service or async drive. It requires a
supported robot, an operator at the independent cutoff, safe-boot firmware,
18 disabled output readbacks and an initially unpowered downstream rail. It
sends no joint targets or servo-enable command. It requests a short relay
pulse, checks output isolation and samples voltage/current throughout it,
requests relay-open in a `finally` block, then checks the outputs and rail
again. JSON includes elapsed times, every powered sample (also on failure),
and whether relay-open was acknowledged. Early overcurrent or overvoltage
ends the pulse; voltage below the expected operating minimum is allowed while
the relay closes but must reach the existing range by the final sample.
The post-open rail must still discharge below 0.5 V within two seconds for
the test to pass. USB failure cannot guarantee the relay-open request reaches the
Pico; the operator must use the physical cutoff. It does not qualify servo
movement or a standing robot. See the [first-power procedure](../docs/FIRST_POWERED_BRINGUP.md)
for the 2026-10-07 observation and its indeterminate 100 ms post-open voltage.
Do not run it unattended or automatically.

## Observe-only IMU transport and recorded display

`tools/stream_imu_tls.py` consumes acquisition JSONL from a **same-host** reader
or `tools/replay_imu_capture.py`. It keeps bounded latest-channel state and
answers fresh server polls over mutual TLS, separate from actuator requests.
It opens no serial device and sends no device commands. The off-robot
`hexapod-server/tools/observe_imu_server.py` pins the sensor certificate,
revalidates frames/values and bounds receipt age using request RTT. No remote
clock-origin comparison or control-estimator injection is used. The optional
observer shadow estimate is a separate diagnostic, not active robot fusion.

Run from repo root; see [IMU_OBSERVATION_PROTOCOL.md](../docs/IMU_OBSERVATION_PROTOCOL.md)
for **all options**, credential requirements, recorded/live pipeline examples,
wire schema, loopback display/shared-clock requirements and tests. The
visualiser's **Physical IMU (observe only)** panel shows unqualified readings,
ages and recorded provenance. Saved captures remain unchanged. Services are
not automatically installed/started; Pi tests remain deferred.

Recorded captures can be viewed without a device using
`python3 scripts/preview_imu_recording.py /path/to/EXISTING-CAPTURE.jsonl`
(from repo root; visualiser built first). The launcher uses disposable local
test credentials and no command socket. [All preview flags and QA](../docs/IMU_OBSERVATION_PROTOCOL.md#one-command-local-recorded-preview).
Add `--shadow-output /path/to/NEW-SHADOW.jsonl` to retain an optional private
diagnostic estimate log without opening hardware. Existing files are rejected.
Direct observer `--shadow-jsonl`, assumed mounting and tilt time-constant options,
poll-clock limitations and reset behavior are described in the
[shared source/shadow contract](../docs/IMU_OBSERVATION_PROTOCOL.md#shared-source-contract-and-optional-shadow-estimator).

## Read-only IMU bench (not estimator integration)

The connected Yahboom IMU was tested on Windows at 115200 baud with the
newer `7E 23` protocol. See [HARDWARE_IMU_CAMPAIGN.md](../docs/HARDWARE_IMU_CAMPAIGN.md)
for results, protocol sources and outstanding calibration/axis tests.

From a local Windows repo checkout in PowerShell, close other serial tools:

```powershell
New-Item -ItemType Directory -Force hexapod-pi-bridge/captures
./hexapod-pi-bridge/tools/capture_imu_windows.ps1 -Port COM3 -Baud 115200 -Seconds 10 -OutputPath hexapod-pi-bridge/captures/NEW-CAPTURE.jsonl
```

Use the verified port and a new filename. No configuration or calibration
commands are sent. From repo root in Linux/WSL (Python standard library only):

```bash
python3 hexapod-pi-bridge/tools/yahboom_imu.py hexapod-pi-bridge/captures/NEW-CAPTURE.jsonl --report hexapod-pi-bridge/captures/NEW-REPORT.json
ctest --test-dir hexapod-pi-bridge/build -R yahboom_imu_decoder --output-on-failure
```

Captures/reports are ignored local data. Host receipt timestamps do not prove
sensor acquisition time. Sensor-to-body axes, freshness and calibration must
be qualified before server integration. The daemon still has no sensor drivers.

For a flat yaw-response test, capture for 30 seconds: still 5 s, clockwise
about 90° over 5 s looking down, hold 5 s, return over 5 s, still 10 s.
The report includes nonzero gyro counts, signed rate ranges, estimated gyro
integrals, unwrapped yaw excursion and endpoint change. These are diagnostics,
not automatic calibration or pass thresholds. Gyro Z approximates Euler yaw
rate only while near-flat; receipt-time integration is not an acquisition-time
or precision-angle measurement. A zero round-trip integral alone does not
prove the gyro responded: check signed excursions and nonzero samples too.

For operator-assisted checks, prefer a 45-second single-turn capture: start
with the device still, verify capture is active, then cue one clockwise turn
of about 90° over 5–10 s and a final hold without returning. This avoids
losing the initial turn to command startup/message delay. Windowed endpoint
angles require actual stationary holds; the report includes endpoint gyro
peaks and first-to-last yaw so a moving reference is visible. Approximate
manual angles are response checks, not precision calibration references.

The report also includes tilt-corrected gyro yaw (ZYX, guarded against gimbal
lock), scale-invariant quaternion/Euler consistency without changing the raw
quaternion, and first/last magnetic norms in unqualified vendor units. These
are offline diagnostics, not a heading qualification or estimator input.
Keep the turn centred in one spot, with cable slack, away from magnetic sources;
changing location can change the field as well as orientation. The confirmed
single-turn bench showed roughly 88° gyro travel but 58° fused heading change;
the no-phone repeat showed roughly 85° vs 64° with a much more stable magnetic
norm. After one approved magnetic calibration, the repeat showed roughly 84°
gyro-derived yaw vs 93° fused heading (same-span disagreement about 8.4°, down
from 21.3°). This is encouraging, not a precision accuracy pass. Heading remains
unqualified pending repeat measured turns, clean holds and mounting checks.

## Deliberate IMU identification and calibration

These Windows helpers are separate from the read-only capture script and the
actuator daemon. Run from a local Windows repo checkout in PowerShell, with
other serial tools closed. Preview commands without opening a port:

```powershell
./hexapod-pi-bridge/tools/query_imu_version_windows.ps1 -Port COM3 -DryRun
./hexapod-pi-bridge/tools/calibrate_imu_magnetometer_windows.ps1 -Port COM3 -DryRun
```

Firmware query (one non-mutating version request, three-second capture):

```powershell
./hexapod-pi-bridge/tools/query_imu_version_windows.ps1 -Port COM3 -OutputPath hexapod-pi-bridge/captures/NEW-VERSION.jsonl
```

The connected module reports firmware **1.0.0**. This does not identify its
exact board revision or active fusion mode. The documented serial interface
sets the 6/9-axis mode but does not provide a mode getter; do not guess the
previous mode or silently change it.

The full command/register coverage matrix, workbook errors and remaining
interface batches are in the campaign's
[protocol inventory](../docs/HARDWARE_IMU_CAMPAIGN.md#protocol-capability-and-implementation-inventory--2026-09-29).
Rate/mode encoders, offline previews and recorded-request replay are implemented.
An explicit [C++ report-rate bench tool](#explicit-yahboom-report-rate-trial)
and a [shared rate/mode/query workflow](#explicit-yahboom-configuration-and-firmware-query)
are host-tested; physical setting changes remain deferred. Neither rate nor
algorithm has a documented acknowledgement.
I2C register `0x61` offers mode readback only over a separately
wired I2C interface; it is not readable through our USB helpers. Mode switching
is documented only for 9/10-axis modules. Fixed decoding scales are not
configurable hardware sensor ranges.

### Offline rate/mode previews

From the repository root in Linux/WSL (Python standard library only):

```bash
python3 hexapod-pi-bridge/tools/yahboom_imu.py --preview-report-rate-hz 50
python3 hexapod-pi-bridge/tools/yahboom_imu.py --preview-algorithm 6
```

These commands only print JSON and encoded command bytes. They do not open a
serial port, send bytes, change a device setting or install a driver. Choose
exactly one preview, without a capture argument. Rate must be an integer in
10–100; algorithm must be 6 or 9 and requires a 9/10-axis module. Invalid values
are rejected rather than clamped. Optional `--report NEW-PREVIEW.json` creates
a new local preview file without overwriting existing data.

### Explicit Yahboom report-rate trial

`hexapod-yahboom-rate` is a separate C++ **bench writer**, not an option on the
receive-only `hexapod-yahboom` service. Nothing in the server or service templates
invokes it, and installation does not change the IMU. Rate means **report/output
cadence**, not a verified internal acquisition frequency. Legal integer rates
are 10–100 Hz; 100 Hz is the candidate for later physical timing validation,
not an estimator-admission decision.

From repo root in Linux/WSL, build and preview (no device access):

```bash
cmake -S hexapod-pi-bridge -B hexapod-pi-bridge/build-tests
cmake --build hexapod-pi-bridge/build-tests --target hexapod-yahboom-rate hexapod-sensor-replay -j2
hexapod-pi-bridge/build-tests/hexapod-yahboom-rate --report-rate-hz 100
ctest --test-dir hexapod-pi-bridge/build-tests -R 'yahboom_rate_(statistics|trial)' --output-on-failure
```

**The following is a later physical operation, not part of software-only
preparation.** After separate approval, review the IMU's by-id path and stop
its other readers/services. The reviewed device uses CH340 VID/PID `1a86:7523`;
that adapter has no unique serial and does not by itself identify the module.
The tool additionally requires a valid four-channel Yahboom baseline, obtains
serial locks, and refuses Pico/ACM/UART paths. Do not unplug/replug or run
another serial consumer during a trial.

```bash
hexapod-pi-bridge/build-tests/hexapod-yahboom-rate \
  --execute --confirm-rate-change --report-rate-hz 100 \
  --serial-device /dev/serial/by-id/REPLACE_WITH_REVIEWED_IMU \
  --baseline-ms 5000 --settle-ms 2000 --after-ms 10000 \
  --capture-file /ABSOLUTE/NEW-rate-raw.jsonl \
  --report-file /ABSOLUTE/NEW-rate-trial.jsonl
```

Both files must be new; they are owner-only and reserved before serial access.
The baseline must contain at least three valid frames per channel spanning
more than one receipt time, with the last frame no older than 200 ms and no corrupt frames.
Hardware baseline/after windows are bounded to 2–60 seconds. The tool records
the intent before sending **one** seven-byte `0x60` command, records all received
bytes through the declared transition and after windows, and sends no other
command. Interruptions/disconnects do not trigger retries, reconnects, calibration,
reset, or guessed restoration of the old rate. If transmission was partial or
complete, the setting may have changed even when the trial fails. Exit 0 means
the bounded trial completed with a structurally healthy after stream, **not**
that the requested rate was accepted; exit 2 means the after stream was unhealthy.
Inspect measured per-channel rates even after exit 0: an ignored command is a
valid, explicitly unconfirmed diagnostic result.

Read-only analysis, executable on a host without the device:

```bash
python3 hexapod-pi-bridge/tools/analyze_yahboom_rate_trial.py \
  /ABSOLUTE/NEW-rate-trial.jsonl /ABSOLUTE/NEW-rate-raw.jsonl \
  --report /ABSOLUTE/NEW-rate-analysis.json
```

The analyzer validates schema, command allowlist, phase chronology, raw capture
checksum/identity binding and every recorded statistic against raw bytes.
Its input is the native C++ `hexapod_sensor_capture` format, not the older
Python `hexapod_imu_acquisition` recordings; those keep their existing analyzer.
It reports all four channel rates separately, same-receipt batching, receipt
interval p50/p95/p99, maximum gap and leading/trailing silence. Zero intervals
are kept rather than replaced by invented per-packet times. Without a device
sequence counter, gaps/counts cannot establish exact packet loss; receipt jitter
cannot establish acquisition jitter. No acknowledgement, serial readback,
persistence, timing or control qualification is claimed. Failed/incomplete
trials remain diagnostic evidence; use `hexapod-sensor-replay CAPTURE --allow-failed`
to inspect their raw stream, not the completed-trial analyzer.

For a later approved restart/power-cycle check, use the ordinary receive-only
`hexapod-yahboom --capture` workflow to make a **new** capture, then:

```bash
python3 hexapod-pi-bridge/tools/analyze_yahboom_rate_trial.py \
  --capture-only /ABSOLUTE/NEW-post-restart-raw.jsonl
```

Do not reapply the rate before checking persistence. Neither analyzer mode
opens serial/network, and neither automatically awards persistence or fusion
qualification. No physical rate trial or restart check was performed for this
software batch. The algorithm/calibration settings, sensor service permissions,
control defaults and frozen fusion artifacts are unchanged.

The existing replay analyzer also understands deliberately recorded
`report-rate-configuration` and `algorithm-configuration` JSONL captures.
The schema-1 header must include `command_hex` plus exactly one matching field:
`requested_report_rate_hz` or `requested_algorithm`. Replay requires exactly
one `tx` record with the same encoded command and an integer timestamp within
the capture. Missing/duplicate transmission, invalid values, altered bytes,
mixed requests, clear/reset and undocumented commands are rejected. There is
no native writer for these **legacy Python capture formats**; their tests use
synthetic offline records. The C++ tools use the native raw capture plus trial
format and the separate auditors described here, not this legacy replay path.

Configuration evidence always reports `requested_unconfirmed`, not a verified
device setting. A firmware reply or an invented status frame cannot confirm
these no-ack setters. Rate replay reports per-channel post-transmit receipt
counts, grouping, gaps and interval-rate estimates, without a pass threshold.
Matching observed cadence is not readback or proof of persistence; buffered
samples acquired before the command can arrive later. One receipt group has
no usable rate estimate. USB receipt time is not internal sample/acquisition
time, and mode is never inferred from motion or unrelated replies.

### Receipt-rate profiles (diagnostic only)

The software example `docs/testing-baselines/hardware/imu-receipt-profile-software-100hz-v1.json`
declares a requested 100 Hz, per-channel observed 90–110 Hz, ten receipt groups,
inter-group gap at most 50 ms and batched-frame fraction at most 0.75. This is
an explicit **software diagnostic profile**, not calibrated acquisition bounds
or a change to the fusion gates. It never counts four channels as four raw-IMU
updates. Leading/trailing silence and end-of-stream health are reported
separately; a compatible cadence can still end in stale data.

From repo root in Linux/WSL, analyze an ordinary native C++ capture:

```bash
python3 hexapod-pi-bridge/tools/analyze_yahboom_receipt_profile.py \
  docs/testing-baselines/hardware/imu-receipt-profile-software-100hz-v1.json \
  /ABSOLUTE/NEW-steady-rate-raw.jsonl --report /ABSOLUTE/NEW-profile-audit.json
```

For a mixed before/after **rate trial**, add `--trial /ABSOLUTE/NEW-rate-trial.jsonl`.
The strict existing auditor binds it to the raw capture and the same requested
rate, then uses its declared **after** window. There is no hand-picked slice.
An algorithm/firmware query cannot establish a rate and is rejected here.
Without a trial, the request is only a profile declaration; with a validated
rate trial it is host-transmit evidence, still **not readback**. Exit 0 means
valid analysis, not necessarily `receipt_compatible=true`; inspect that field
and the per-channel mismatch/gap/batching reasons.

These Linux offline auditors use O_PATH/procfs to verify a bounded regular
inode before data access, rejecting symlinks and devices without activating a
serial driver. Reports are new owner-only files; originals are never changed.
No rate mismatch triggers reconfiguration, and compatible decoded-wire cadence
does not prove lossless TLS/server delivery, acquisition timing or fusion
qualification. See the [end-to-end replay](../hexapod-server/README.md#native-100-hz-replay-and-interval-preparation).

### Explicit Yahboom configuration and firmware query

The C++ `hexapod-yahboom-config` uses the same command allowlist, serial locking,
raw recording and before/transition/after evidence transport as the rate-only
tool. It permits exactly **one operation per trial**:

| Operation | Selection | Evidence / limitations |
|---|---|---|
| Report rate | `--report-rate-hz 10..100` | Request only; inspect each channel's observed receipt cadence |
| Attitude algorithm | `--algorithm 6` or `9` | 9/10-axis hardware only; heading-impact review required; active mode stays unknown without readback |
| Firmware query | `--query-firmware` | One non-setting query; checksummed `0x01` version reply observed, missing or conflicting |

Ten-axis hardware does not imply an algorithm value of `10`: the documented
attitude choices are 6/9, with the barometer as a separate channel. This tool
requires healthy raw IMU, quaternion and Euler channels; the barometer is
recorded when present but optional for 9-axis modules. This is explicit in the
new trial schema. The old `hexapod-yahboom-rate` entry point retains its rate-only
flags, original four-channel requirement and existing evidence schema; it
rejects algorithm/query flags rather than silently acquiring extra capabilities.

Build and preview from repo root in Linux/WSL; **no physical device is opened**:

```bash
cmake --build hexapod-pi-bridge/build-tests --target hexapod-yahboom-config -j2
hexapod-pi-bridge/build-tests/hexapod-yahboom-config --capabilities
hexapod-pi-bridge/build-tests/hexapod-yahboom-config --report-rate-hz 100
hexapod-pi-bridge/build-tests/hexapod-yahboom-config --algorithm 6
hexapod-pi-bridge/build-tests/hexapod-yahboom-config --query-firmware
ctest --test-dir hexapod-pi-bridge/build-tests -R 'yahboom_(rate|configuration)' --output-on-failure
```

The default with no selection prints capabilities, not a guessed current
configuration. There is no generic opcode, arbitrary raw command, calibration,
clear/reset, temperature, baud, scaling or hardware-range option. No automatic
startup setting, guessed restoration, retry or implicit sequence is added.

**Future physical operation only, after separate approval and identity/ownership
review.** These examples are not executed by the build, installer or service.
Stop other readers and preserve calibration; do not automatically reselect an
algorithm simply because firmware was queried. To request an algorithm:

```bash
hexapod-pi-bridge/build-tests/hexapod-yahboom-config \
  --algorithm 6 --execute --confirm-setting-change \
  --confirm-9-or-10-axis --confirm-heading-impact \
  --serial-device /dev/serial/by-id/REPLACE_WITH_REVIEWED_IMU \
  --capture-file /ABSOLUTE/NEW-algorithm-raw.jsonl \
  --report-file /ABSOLUTE/NEW-algorithm-trial.jsonl
```

The module-family and heading flags are **operator assertions**, not automatic
hardware identification. Algorithm changes may alter the attitude/heading used
by observers; no previous algorithm is read, backed up or restored. Successful
host transmission and an apparently changed heading do not establish which
algorithm is active. The footer keeps `active_algorithm_known=false` and
`operation_effect_confirmed=false`. Unrelated `0x81` status and version frames
cannot acknowledge these no-ack setters.

A firmware query instead uses device-review consent, not setting-change consent:

```bash
hexapod-pi-bridge/build-tests/hexapod-yahboom-config \
  --query-firmware --execute --confirm-imu-reviewed \
  --serial-device /dev/serial/by-id/REPLACE_WITH_REVIEWED_IMU \
  --capture-file /ABSOLUTE/NEW-version-raw.jsonl \
  --report-file /ABSOLUTE/NEW-version-trial.jsonl
```

Version parsing uses the complete raw stream. Replies first received before
the query, including frames completed from a pre-query prefix, are excluded.
Post-write host receipts still cannot rule out old device/USB-buffered data:
there is no transaction nonce or authenticated device reply. Missing/corrupt
replies do not trigger another query; conflicting versions are reported without
selecting a winner. Exit 0 requires a healthy after stream and, for queries,
consistent version evidence. Exit 2 marks an unhealthy after stream or missing/
conflicting query evidence. Setters always remain `requested_unconfirmed`.

The new completed-trial auditor is read-only, with strict operation/schema,
assertion, command, checksum and raw/statistic/reply agreement checks:

```bash
python3 hexapod-pi-bridge/tools/analyze_yahboom_configuration.py \
  /ABSOLUTE/NEW-algorithm-trial.jsonl /ABSOLUTE/NEW-algorithm-raw.jsonl \
  --report /ABSOLUTE/NEW-configuration-analysis.json
```

It also audits firmware-query trials, and has the same receive-only
`--capture-only` mode as the rate analyzer. It never upgrades a request or a
version reply to calibration, persistence, timing, mode-readback or control
qualification. Both tools leave the original receive-only producer and sensor
service permissions unchanged. No physical setting/query was performed in this
batch. Calibration remains a separate operator procedure below; temperature
command ambiguities and irreversible reset are not exposed by this tool.

### Calibration procedure preparation (no execution)

`hexapod-yahboom-calibration-plan` is a separate C++ **write-free** preview, not
an extension of ordinary configuration. It is not linked to serial/network/
GPIO transport, accepts no device or `--execute` option, and cannot calibrate
the module. Run from repo root:

```bash
cmake --build hexapod-pi-bridge/build-tests --target hexapod-yahboom-calibration-plan -j2
hexapod-pi-bridge/build-tests/hexapod-yahboom-calibration-plan --kind gyro-accelerometer
hexapod-pi-bridge/build-tests/hexapod-yahboom-calibration-plan --kind magnetometer --duration-s 60
ctest --test-dir hexapod-pi-bridge/build-tests -R 'yahboom_(receipt_profile|calibration_plan)' --output-on-failure
```

The preview records the protocol-verified **start-only** bytes (`0x70` or
`0x71`, value 1), matching status function and a checklist to review the vendor's
stationary-pose or magnetic-rotation procedure. A pure bounded C++ status oracle
is tested on missing, stale, wrong-function, corrupt, failed and conflicting
replies. Status zero means **failure**, not progress; reported success is not
accuracy qualification. Receipt timing is not an authenticated transaction.

This prepares a later separately authorized supervised procedure, not a live
Linux calibration writer. Stored corrections may change and cannot be backed
up through the documented USB interface; capture expiry does not cancel an
operation. Clear/reset and the unresolved temperature command remain absent.
No calibration, firmware or setting was applied for this batch.

#### Existing supervised Windows magnetic calibration

Magnetometer calibration **updates stored corrections**. The USB protocol
does not expose a backup of previous coefficients. Obtain deliberate approval
and operator readiness, remove magnetic objects and arrange cable slack.
Start rotating the module slowly through all three axes immediately after the
start cue; the module's calibration window can be shorter than the capture. This
does not calibrate the gyro/accelerometer, reset user data or change fusion
mode. Do not invoke it unattended or as part of startup:

```powershell
./hexapod-pi-bridge/tools/calibrate_imu_magnetometer_windows.ps1 -Port COM3 -ApplyCalibration -Seconds 60 -OutputPath hexapod-pi-bridge/captures/NEW-MAG-CALIBRATION.jsonl
```

The helper sends one calibration-start command and records all received bytes,
not arbitrary commands or automatic retries. Replay either capture from repo
root in Linux/WSL with the existing `yahboom_imu.py ... --report NEW-REPORT.json`.
The analyzer requires matching transmit evidence and a fresh checksummed reply.
For calibration it accepts only the matching magnetometer success status;
missing, failed or conflicting status returns an error. Host capture expiry
does **not** cancel a module calibration. Do not assume an expired capture is
success or restart/reset the module automatically.

On the attached firmware, success arrived after about ten seconds even though
the host recorded for sixty. During that interval the module emitted ASCII
diagnostics instead of binary IMU frames; the strict decoder safely discards
these bytes. The sixty-second capture is not evidence of sixty seconds of
calibration coverage, and gyro integration across this output gap is not valid
for heading qualification. Preserve the raw evidence and verify the reply.

Even a reported calibration success requires a fresh stationary check and
the same controlled 90° turn before heading is considered usable. Current
status and raw evidence are in the hardware IMU campaign. Existing files
cannot be overwritten, and serial ports close on success/error. On a WSL UNC
checkout, use a trusted local copy of these helpers; do not lower execution
policy or execute the manufacturer's calibration scripts without review.

## Main-hub Wi-Fi preference — 2026-10-14

The operator identified the Ultra Hub/main-router path as the desired path,
while the CP2506VABMF extender must remain available to other devices. The
reviewed main-hub 5 GHz BSSID is `DA:D8:E5:CD:3D:2A` (channel100); the slow
extender-path BSSID was `62:D8:E5:BE:EA:F1` (channel36). These are both 5 GHz.
No router/extender setting, Wi-Fi password, firewall allowlist or lease changed.

### Windows session preparation

`scripts/wifi_ap_control.cpp` uses the Windows Native Wi-Fi API to request a
specific BSSID with an existing saved profile. It checks the actual resulting
association, waits at most15 seconds for each requested connection, and attempts
the preceding association on request failure. It does not export credentials.
`scripts/prepare_main_hub.ps1` adds the reviewed host-IP check and optional Intel
roaming setting. It is an explicit preflight, **not a server launch hook**.

For a WSL UNC checkout under RemoteSigned policy, copy these three reviewed
files into a local Windows folder, then build there. Do not bypass execution
policy. Installed Visual Studio C++ tools/Windows SDK are required; no downloads
are performed. An existing local build is at
`$env:LOCALAPPDATA\Hexapod\wifi-ap-build`.

```powershell
# Run from the trusted local folder containing the three sibling files:
# wifi_ap_control.cpp, build_wifi_ap_control.ps1, prepare_main_hub.ps1.
./build_wifi_ap_control.ps1

# Default: read-only AP/IP check; no reconnect or motor commands.
& "$env:LOCALAPPDATA\Hexapod\wifi-ap-build\prepare_main_hub.ps1" -Mode Check

# Explicitly request the main hub if on another AP; this can interrupt SSH.
& "$env:LOCALAPPDATA\Hexapod\wifi-ap-build\prepare_main_hub.ps1" -Mode Connect

# Administrator PowerShell only, after connecting to the reviewed main AP:
& "$env:LOCALAPPDATA\Hexapod\wifi-ap-build\prepare_main_hub.ps1" -Mode ApplyRoaming
# Restore the original adapter setting; this also reconnects/checks the main AP.
& "$env:LOCALAPPDATA\Hexapod\wifi-ap-build\prepare_main_hub.ps1" -Mode RestoreRoaming
```

Defaults are adapter `Wi-Fi`, profile `VodafoneCD2D1A`, main-hub BSSID above,
and approved Windows IPv4 `192.168.1.15`. These are explicit site settings,
overrideable with `-AdapterName`, `-Profile`, `-Bssid`, `-AllowedIpv4` and
`-HelperPath`. Do not change `-AllowedIpv4` without separately reviewing the Pi
firewall. A changed DHCP address fails closed; the wrapper never changes rules.
`-ResultPath` optionally records the result. Failure exits nonzero.

On the installed Intel Wireless-AC9560, roaming changed from `3. Medium`
(registry value2) to `1. Lowest` (value0). The adapter was restarted and the
setting read back. Its original setting is preserved in
`$env:LOCALAPPDATA\Hexapod\wifi-roaming-backup.json`; subsequent applies do not
overwrite it. This is a **global adapter setting**, not a persistent Windows
BSSID lock. Lowest delays roaming until the current signal is very weak;
it does not guarantee initial AP choice or prevent a later roam. Recheck before
each session. A failed setting change attempts to restore the saved setting,
but connection must be requalified afterwards. No automatic motor startup.

### Pi preference and fail-closed startup guard

The persistent `hexapod-main-hub` NetworkManager profile clones the existing
profile **on the Pi**, pins the reviewed BSSID, preserves the live MAC/DHCP
identity, and has autoconnect priority100. The original `VodafoneCD2D1A`
profile remains unchanged at priority0 for recovery. Power saving remains ON.
If the main hub disappears, NetworkManager may use an original roaming
profile. Higher priority is not a ban on that fallback.

The site-specific `deploy/main-hub-guard.conf.example` is installed as
`20-main-hub.conf` under each bridge service's `/etc/systemd/system/...service.d/`.
It runs `/usr/local/libexec/hexapod/check_main_hub.sh wlan0 DA:D8:E5:CD:3D:2A`
before startup. That script uses cached NetworkManager status (`--rescan no`),
rejects disconnected/other/ambiguous AP state, and neither reconnects Wi-Fi nor
starts any service. Existing credential preflights are preserved.

This guard runs **at startup only**. It is not continuous AP monitoring;
existing runtime leases/watchdogs are unchanged. Moving the robot outside
main-hub coverage or replacing the AP requires a reviewed network configuration,
not disabling freshness checks. For a future wired deployment, review/remove
this site-specific wireless guard explicitly rather than silently bypassing it.

Read-only checks and explicit profile rollback (SSH may disconnect):

```bash
nmcli -g GENERAL.CONNECTION,IP4.ADDRESS device show wlan0
bash scripts/check_main_hub.sh wlan0 DA:D8:E5:CD:3D:2A

# Restore the original unpinned profile preference, if deliberately required.
# First keep both motor services inactive. The AP startup guard remains in force.
sudo nmcli connection modify hexapod-main-hub connection.autoconnect no
sudo nmcli connection up uuid f41019b4-b487-4163-9e73-0e76b54dc81e ifname wlan0
```

Before the live switch a Pi-local rollback timer was armed; after reconnect,
the AP/profile/MAC/IP were verified and the timer cancelled. The diagnostics
bridge remains inactive. The drive base unit is **not installed or started**;
only its future startup drop-in is prepared. No reboot qualification yet.

Short network checks on this configuration: Windows→Pi20/20, mean8.95 ms,
max32 ms; WSL→Pi20/20, mean7.288 ms/max23.940 ms; Pi→router40/40,
mean4.881 ms/max6.544 ms. This improves the earlier loss/second-long spikes,
but is not an authenticated sonar/clock/target-lease qualification or proof
that a synchronous2 ms bus is viable. No sonar or motor service was started.
See the [campaign result](../docs/HARDWARE_IMU_CAMPAIGN.md#main-hub-preference-applied-on-windows-and-pi--2026-10-14).

Software checks: native Windows and WSL AP policy self-tests, Pi guard mocked
tests, deployment package tests, and positive/negative live AP guard readback.
The Windows wrong-AP reconnect/rollback branch was not exercised live because
the host was already on the main AP; no forced bad-path experiment was needed.

### Authenticated remesure and precise clock diagnostic

Two subsequent60 s main-hub trials, power saving ON, used the unchanged Pi
binary and existing mutual-TLS credentials with a server in `config.sim.txt`:
polling reached sample599 with1691/1691 active telemetry records fresh, RTT
p95/max6.798/7.923 ms, and no retransmissions. Stream also reached599 with no
retransmissions, but6/1696 active telemetry records correctly became stale/null.
The stream's conservative fence age plus source age and local elapsed time
occasionally crosses300 ms between updates. Its fence interval is not RTT.
Keep polling default; no freshness relaxation or hidden reconnect. Both source
runs released GPIO; temporary9874 firewall table removed, motor services
inactive. No automatic observer installed or sensor-control promotion.

`tools/measure_clock_pair.py` now uses Windows'
[`GetSystemTimePreciseAsFileTime`](https://learn.microsoft.com/en-us/windows/win32/api/sysinfoapi/nf-sysinfoapi-getsystemtimepreciseasfiletime)
instead of Python3.12's coarse wall-clock implementation. Python switched its
own Windows wall-clock implementation in3.13
([documentation](https://docs.python.org/3/library/time.html#time.time)).
The installed3.12 bench runtime exposed15.625 ms resolution; millisecond queries
could have identical host timestamps and falsely fail the interval check.
This fix changes only measurement, not the system clock or100 ms target lease.
Linux continues using `time.time_ns()`.

The tool rejects backwards/impossible intervals and reports:

- Tightest individual offset interval, and a broad envelope of all observations.
- Common intersection **only if a constant offset fits all samples**; otherwise null.
- Wall-clock implementation and an explicit refusal to qualify future drift/control.

Neither the tightest interval nor an intersection proves ongoing synchronization.
Current100-sample probes over an authenticated SSH loopback tunnel bounded
Pi-minus-Windows to roughly−0.5..+2.0 ms; Pi-minus-WSL varied between batches
(−10.8..−8.6 ms in one, +0.8..+3.1 ms later). Both operating-system health and
fresh direct measurements remain necessary. No static uncertainty setting was
changed and no motor listener was started for these measurements.

For this bench, the Pi clock listener bound `127.0.0.1:19873` only, reached via
an existing authenticated SSH local-forward, not an exposed plaintext LAN port.
The same tool supports explicit `--serve` / `--probe`, `--host`, `--port`,
`--samples` (1..100) and `--period-ms` (0..1000). Establish the loopback SSH
tunnel first, then start the bounded peer and probe within its20 s accept limit.
The client remains a bench diagnostic; do not provision a motor lease from it.
See [results and boundaries](../docs/HARDWARE_IMU_CAMPAIGN.md#main-hub-authenticated-sonar-and-clock-remesure--2026-10-14).

## Optional persistent sonar service (packaging only)

`deploy/hexapod-sonar.service`, `sonar.env.example`,
`hexapod-sonar-firewall.service` and `sonar-firewall.nft.example` package
the standalone C++ observer, **not** the motor bridge. They have not been
installed/enabled by this software batch. Defaults remain bounded captures;
only explicit `--serve --continuous` samples until SIGINT/SIGTERM.
`--continuous` is rejected for other modes and cannot be combined with
`--duration-s`. Individual echo/trigger waits retain their bounds and
shutdown requests trigger LOW/releases GPIO. Range-summary storage is capped
at the last 3,000 plausible readings; per-sample output can be handled by
journald retention rather than an unbounded capture file.

The service uses a dedicated non-login `hexapod-sonar` account and GPIO-only
device policy (no USB tty allowance), no capabilities, read-only system/home,
private temporary directory, and **Restart=no**. Its firewall dependency must
load first; stopping that dependency stops sonar. The example narrowly allows
9874 from the reviewed 192.168.1.15 on wlan0, otherwise drops that port without
changing motor/SSH firewall rules. It fails closed if DHCP changes the reviewed
client address. The explicit listen IPv4 must also be reviewed if the Pi address
changes; this package does not reconnect Wi-Fi or silently discover a new peer.

Installation/activation is a later, explicit operator step:

1. Review level conversion, common ground, GPIO17 TRIG/GPIO27 ECHO and the
   previously identified **external idle-low** requirement. Software shutdown
   does not prove the pin stays LOW after ownership release or at boot.
2. Create the dedicated account with GPIO membership. Install binary and unit
   templates as root-owned files; install env/firewall configuration under
   `/etc/hexapod-sonar` (root:hexapod-sonar, directory 0750).
3. Provision a role-correct Pi leaf/key and trust CAs for this account.
   Key owner must be `hexapod-sonar`, mode0600; do not relax or copy the motor
   bridge's private key into source control. The existing credential preflight
   checks owner, trust, validity and DNS before requesting GPIO.
4. Review GPIO chip path against RP1 metadata, listen address, certificate DNS
   SAN, sample period/sound speed, and the client-IP firewall. The example env
   deliberately has `WIRING_REVIEWED=no`; a start fails until it is explicitly
   reviewed and changed to `yes`.
5. Verify unit syntax and perform the sensor-only hardware qualification.
   Only then manually start (or explicitly enable at boot) `hexapod-sonar`.
   It never starts a motor unit, enables servos or changes the relay.

The reader itself still identifies observations as unqualified and unmapped.
Acoustic-origin and beam-axis annotation are configured on the server; see
[mounting and simulation](../hexapod-server/README.md#sonar-mounting-and-physics-simulation).
The MTF shadow comparison and physical qualification remain deferred.
The server now has a separately explicit, bounded
[experimental STAND height aid and separate guarded WALK opt-in](../hexapod-server/README.md#experimental-sonar-height-aid-opt-in).
This does not change the reader's qualification flags, motor transport, service
defaults or permission to activate the robot.

The separate MTF producer can feed the server's
[experimental planar velocity shadow/physics aid](../hexapod-server/README.md#experimental-planar-velocity-fusion-opt-in).
That does not change Pi producer/service defaults or qualification. Physical
velocity aiding remains blocked until authenticated mapped body IMU ingress
and physical qualification are available; observation is not motor authority.

### Native Yahboom body IMU producer

`hexapod-yahboom` is a standalone C++ receive-only reader, not linked to the
motor bridge. Default execution is a dry-run: no serial/network access. It
does not send settings, calibration, version queries or actuator commands.
Build from the repo root:

```bash
cmake -S hexapod-pi-bridge -B hexapod-pi-bridge/build-tests -DBUILD_TESTING=ON
cmake --build hexapod-pi-bridge/build-tests --target hexapod-yahboom test_body_imu_observation -j2
ctest --test-dir hexapod-pi-bridge/build-tests -R 'body_imu_' --output-on-failure
```

A later reviewed sensor-only launch on the Pi (not activated by this batch):

```bash
hexapod-yahboom --serve --confirm-imu-reviewed \
  --serial-device /dev/serial/by-id/YOUR_REVIEWED_IMU \
  --listen YOUR_REVIEWED_PI_IPV4 --port 9876 \
  --ca-file /PRIVATE/client-ca.pem --server-cert /PRIVATE/imu-server.pem \
  --server-key /PRIVATE/imu-server.key --duration-s 30
```

Requires an explicit by-id path, 115200 8N1, complete mutual-TLS credentials,
verified host/certificate identity and an owner-only server key. Duration is
1–600 seconds (30 default); `--continuous` is a separate explicit opt-in.
Only bounded software tests may use `--test-pty` under `/dev/pts`; their source
is permanently labelled recorded. No serial scanning or insecure fallback.
Do not run this and the old Python reader against the same IMU. A serial file
lock is required; USB grouping remains receipt timing, not acquisition time.

**HXI2 / port 9876 is distinct from the legacy Python IMU JSON transport**.
It reuses the C++ sensor TLS service with a 10 ms latest-cache push and 16-byte
freshness queries. Raw/quaternion/Euler/barometer channels each have independent
IDs and ages; no packet can freshen another. Original wire checksums, lengths,
float finiteness, quaternion validity, bounded parser memory and source/time
ordering are validated. Checksummed invalid floats invalidate that channel;
corrupt checksums do not refresh it. The source reports no qualification.
No systemd deployment, firmware or module-setting change was performed.
Inactive native service templates are now provided as described below.

The server has separate [mapping/velocity/relative-position shadow opt-ins](../hexapod-server/README.md#authenticated-body-imu-and-relative-odometry-shadow-opt-in).
Physical control promotion remains blocked pending qualification. The existing
Python capture/configuration/observer tools remain available as diagnostics.

### Native sensor packaging and bounded recording

The build supplies inactive observation-only IMU/flow service templates in
`deploy/`, installed only as examples under `share/hexapod-sensors`:
`hexapod-body-imu.service` and `hexapod-optical-flow.service`, matching
firewall units, environment and nftables examples. It does **not** create users,
copy anything to /etc, issue credentials, apply firewall rules, enable or start
units. Existing Python IMU transport is separate and not wire compatible.

Before any later deployment:

1. Review the by-id IMU device and Pi 5 UART0 configuration/protocol. Stop any
   old reader of that device; do not allow multiple consumers.
2. Create dedicated `hexapod-imu` / `hexapod-flow` service accounts with
   dialout access. Keys must be owned by the respective service user and 0600,
   under the matching /etc sensor directory, not in the protected home directory.
3. Provide Pi **server** certificates with reviewed `raspberrypi.ultrahub`
   identity/server EKU and the server-client trust CA. An old IMU client
   certificate is not interchangeable. The existing credentials checker runs
   before serial access; sensor leaves do not confer motor capability.
4. Review listen address and the exact client allowlist. Example ports are 9876
   (HXI2 IMU) and 9875 (flow), allowed only from 192.168.1.15 on wlan0.
   All other sources to those ports are dropped. DHCP address changes fail
   closed and require review; no subnet-wide fallback or ruleset flush.
5. Only after review, change `WIRING_REVIEWED=no` to yes and install/activate
   explicitly. The sensor unit is bound to its firewall unit; stopping the
   firewall stops the sensor. Restart is disabled, and no auto-start is performed
   by CMake. Privileges, writable paths, device access and address families are
   confined; serial device permission is read-only, no GPIO or actuator access.

Continuous services do not record files. The native readers now also provide
bounded capture-only mode and the C++ `hexapod-sensor-replay` tool. Original
bytes, receipt offsets, source identity, clock domain and SHA-256 are retained
in exclusive 0600 files. No overwrite or unbounded logging is permitted.
See [format, commands and timing limitations](../docs/NATIVE_SENSOR_CAPTURE_FORMAT.md).
Recordings never qualify physical control or feed the production estimator.
