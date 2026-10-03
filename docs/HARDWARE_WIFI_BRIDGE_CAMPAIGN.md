# Off-robot server and Wi-Fi bridge campaign

Started: 2026-09-24. Updated: 2026-10-03. Status: **Pi 5 selected; opt-in async targets passed Pi-local and cross-host Wi-Fi/USB tests with the actual Pico and the servo rail disconnected. Relative-clock/lease preflight and a virtual-Pico fault soak are now software-tested. Powered safe-state choice, sustained loaded-Wi-Fi timing and physical fault qualification remain open. Do not use for powered driving yet.**
Architecture and current-code audit: [HARDWARE_LINK_ARCHITECTURE.md](HARDWARE_LINK_ARCHITECTURE.md).
Base checkpoint: `49c5c80` on `main`. This campaign does not certify the
physical robot for walking.

## Pi 5 and Servo 2040 non-actuating bring-up — 2026-09-30

The user confirmed that the Servo 2040 is connected to the Pi 5 by USB and
that the servo power rail is physically disconnected. No relay, servo-enable,
joint-target, calibration, or firmware-flash command was sent.

- The Pi enumerated the Servo 2040 as
  `/dev/serial/by-id/usb-Raspberry_Pi_Pico_E6617C93E344B32B-if00`
  (`ttyACM0`) and the Yahboom IMU's CH340 adapter separately as
  `usb-1a86_USB_Serial-if00-port0` (`ttyUSB0`). Neither device was held open
  by another process during inspection. Pi supply reported
  `vcgencmd get_throttled = 0x0`; clock reported NTP synchronized.
- The Pi's original clean checkout was at `a4af100` (March 2026) and lacked
  `hexapod-pi-bridge/`. Fetching `origin/main` showed a forced update, so the
  original checkout was preserved. A separate detached worktree at
  `/home/volly/pico/hexapod-bringup-20260930` was created at `645775d`.
- On the Pi, the current client host tests passed 3/3 and the native Pi bridge
  tests passed 5/5. The IMU decoder passed 24/24. The bridge was built but not
  installed or launched. `libssl-dev` was installed with user approval; this
  also upgraded `libssl3` and `openssl` to `3.0.18-1~deb12u2+rpt1`.
- A bounded, direct USB probe sent only `HELLO` (protocol 4),
  `GET_SERVOS_ENABLED`, and `GET_FULL_HARDWARE_STATE`. HELLO returned an ACK;
  the full-state response had the expected 86 bytes, finite angles (all zero),
  six contact bits (all zero), rail voltage about 0.052 V, and current 0 A.
  `GET_SERVOS_ENABLED` returned `NACK UNSUPPORTED_COMMAND (0xA6)`, and the
  HELLO ACK lacked the newer capability byte. The connected firmware is thus
  older than the current source. The port was closed after each probe.

This is a **partial USB/logic bring-up only**. Zero contact bits do not qualify
the foot sensors; zero angles are not measured joint feedback. The flashed
firmware variant and startup servo-output state remain unverified. The default
USB firmware in current source enables servo outputs after USB connection;
diagnostics-only Pi bridge mode cannot override that. Do not connect servo
power on this evidence. The robot-specific TLS certificates, service account,
firewall, actual Wi-Fi path, emergency stop, power isolation, link-loss behavior,
and supported powered tests are still open.

### Disabled-at-boot firmware flash and output-state retest

With the user reconfirming the servo rail physically disconnected, the Pi built
`645775d` client firmware with `HEXAPOD_CLIENT_ENABLE_AUX_UART=ON` in the
separate bring-up worktree. This is the existing bench-only dual-port build;
it uses GPIO20/21 as UART1 and keeps all servos disabled at boot. The client
host tests had already passed 3/3. ELF SHA256:
`11a1a5a5dc6afcf5f344f8786041d52f33100bba40d3d2ecef45c528e249f5ec`.

The Pi's installed RP2040 OpenOCD fork (`0.11.0-g8e3c38f`) rejected the
repository's newer `adapter gpio ... -chip` syntax. The equivalent older
`linuxgpiod_gpiochip 4; linuxgpiod_swd_nums 25 24` syntax detected both
RP2040 cores and 2 MiB flash. A complete pre-flash readback was saved at
`/home/volly/pico/servo2040-preflash-20260930.bin` (2,097,152 bytes,
SHA256 `823e0cb515b5765546659d3391a5ef89e893a46a44853e619ee592b3a72a72c9`).
OpenOCD then programmed the new ELF, reported **Verified OK**, and reset the
target. The tracked GPIO configuration has been corrected for this installed
fork; the workaround command, not the old generated helper, performed this
flash.

On the actual board, the new four-byte protocol-4 HELLO ACK, read-only
`GET_SERVOS_ENABLED`, and 86-byte state response all succeeded. All 18 servo
output bits were **0 immediately after the flash/reset and after the 2 s
host-liveness timeout/re-handshake**. A further SWD reset repeated 18/18
disabled; state reported all contact bits 0, rail voltage about 0.046 V, and
current 0 A. The user then unplugged and reconnected only the Pico USB cable
while confirming the servo rail remained disconnected. The Pi kernel recorded
USB disconnect/re-enumeration of the same serial-numbered Pico. After this
true USB power cycle, HELLO and state read again succeeded, and
`GET_SERVOS_ENABLED` returned **18/18 disabled** with rail voltage about
0.046 V and current 0 A. No motor target, servo-enable, relay, calibration,
or KILL command was sent. The servo rail stays disconnected.

This validates the startup *software output state* only. It does not validate
relay polarity, power isolation/backfeed, independent emergency stop, actual
foot sensors, firmware arming under load, or safe behavior on a supported
standing robot. The auxiliary UART build remains a bench candidate, not
authorization for a powered floor trial.

### Diagnostics-only Wi-Fi → Pi → Servo 2040 bench — 2026-09-30

With the servo rail still physically disconnected, the Pi bridge was run in
the foreground, bound to `192.168.1.21:9872`, **without** `--allow-actuation`.
Temporary, two-day mutual-TLS bench certificates were used; the Pi certificate
had the Pi's IP SAN, and the CA private key and client private key remained on
the off-robot host. No service was installed. The off-robot probe sent only
protocol-4 `HELLO`, `GET_SERVOS_ENABLED`, and `GET_FULL_HARDWARE_STATE`; it sent
no target, enable, relay, flash, calibration, or kill command.

- An initial authenticated connection was rejected as `stale-or-invalid-record`
  before any Pico request was forwarded. A 19-sample clock comparison over the
  same LAN found the Pi about **830 ms behind the WSL host** (roughly 2–3 ms
  comparison RTT), exceeding the bridge's 100 ms age / 20 ms future-skew
  bounds. NTP reporting `synchronized` on the Pi alone did not establish
  cross-host synchronisation. A measured `-830 ms` timestamp adjustment was
  applied **only in the read-only bench probe**; the production server has no
  such override. Correct the host/Pi clocks before any server connection.
- Two authenticated sessions completed: 30 and 100 full-state samples, with
  33 and 103 forwarded requests respectively, matching replies, no stale
  responses and no bridge timeouts. A connection without a client certificate
  was rejected; it forwarded no Pico request. The bridge was stopped after the
  tests and the Pico was reopened directly for a final read-only check.
- Every sample reported all **18 servo outputs disabled**, zero contact bits,
  current 0 A, and maximum reported rail voltage about 0.052 V. The final
  direct USB read again found 18 disabled outputs and about 0.046 V. Zero
  contact bits do not test the unsoldered foot switches.
- Wi-Fi path full-state request/response RTT for the 100-sample run, at 50 ms
  sample spacing: p50 **8.21 ms**, p95 **9.60 ms**, p99 **10.23 ms**, max
  **12.90 ms**. A separate 100-sample direct Pi→Pico USB read at the same
  spacing measured p50 **1.94 ms**, p95 **1.95 ms**, p99 **1.96 ms**, max
  **2.00 ms**. These are diagnostic read RTTs, not target-application age or
  a loaded control-loop measurement. WSL and the LAN link are included in the
  Wi-Fi-path number.

**Decision:** the authentication and read-only physical path work, but this
does **not** qualify the current synchronous off-robot 2 ms hardware bus loop:
even the observed median Wi-Fi request/response is over four loop periods.
Measure actual bus misses and applied-target age with a non-actuating harness,
then decide whether to move the time-critical loop/target scheduling to the Pi
or Pico, or redesign transport cadence. Do not increase the bus timeout or
enable actuation to mask this mismatch. Robot-specific credentials, host/Pi
clock synchronisation, firewall, power/isolation and fault tests remain open.

### Asynchronous Wi-Fi boundary with local target scheduling — 2026-10-01

The present server bus step performs a full-state read followed by a target
write; both require a synchronous response. The measured read RTT alone
already exceeds the 2 ms bus period, so an asynchronous boundary is needed
before Wi-Fi can be considered for control. The available servos do not report
actual angle: the current angle field is command echo, not measured feedback.

- [x] Add a Pi-local `AsyncTargetScheduler` policy and CTest.
  It coalesces pending commands to the newest sequence, bounds lease and local
  dispatch cadence, permits one Pico command in flight, and records applied
  state only after a matching real Pico ACK. Epoch change, disconnect,
  expiry, missing/NACKed and late/wrong ACK are exercised without network or
  hardware. Its local deadline check faults even without incoming packets.
  Authorization requires watchdog and safe-boot capability grants,
  disabled-output readback and operator re-arm. The policy is now linked only
  into explicit `--async-drive`, not the read-only path.
- [x] Add a Pi USB-work coordinator and deterministic CTest.
  It serializes state reads and target writes onto one Pico request slot,
  gives due state reads priority over continuing target traffic, rejects a queued target that ages
  out behind a delayed read, marks application only after a matching reply,
  and faults on missing/late/invalid replies or excessive state-read gap.
  State acquisition time remains the USB request start. The coordinator now
  drives the Pi's opt-in event loop independently of the server's 2 ms bus
  period. USB writes and TLS handshakes still have bounded blocking phases.
- [x] Define and host-test a separate version-1 asynchronous frame codec in
  `hexapod-common`: owner epoch, target/state sequence, creation/acquisition
  time, bounded validity, explicit Pi-accepted vs Pico-applied ACK, length,
  CRC and strict version/field validation. The target-ingress helper subtracts
  transport age plus measured clock-uncertainty budget before local queueing.
  Both running peers now use the codec in their opt-in path. A distinct
  `DriveHello` kind separates driving from read-only `Hello`; mixed modes
  and versions still fail closed.
- [x] Add a host-tested latest-only `AsyncStateMailbox`. It rejects stale,
  replayed and old-epoch state, and delivers each state sample once rather
  than treating cached data as a fresh bus read. The opt-in driving adapter
  uses it on a background TLS worker; state angles remain command echo,
  not measured feedback.
- [x] Add an opt-in `--async-readonly` bridge mode, separate from the
  synchronous default. A real-daemon mutual-TLS/pseudo-USB test verifies
  Pi-initiated periodic state reads and timestamped state push, all-output-off
  check, target rejection and mixed-protocol rejection. The mode is physically
  non-actuating by construction and cannot be paired with `--allow-actuation`.
  It is host-tested only; no real-Pi run has occurred.
- [x] Remove blocking TLS state writes from the read-only Pi poll loop. A
  bounded output queue retains one immutable in-flight frame and one latest
  replacement state; an expired in-flight frame faults the link. Queue and
  actual daemon tests pass. USB writes and connection handshakes still have
  bounded blocking phases, and no loaded Pi timing guarantee is claimed.
- [x] Preserve state acquisition age across the Pi USB read. Because the Pico
  full-state reply has no timestamp, the Pi uses the USB request start as a
  conservative acquisition bound. Replies at/after the 100 ms state lease
  are rejected, and the non-blocking TLS output deadline cannot outlive that
  original lease. A pseudo-USB delayed-reply test and exact timing-boundary
  CTest cover this; neither is a loaded-Pi timing qualification.
- [x] Add a separate off-robot `hexapod-async-state-observer` executable and
  fake-TLS-Pi CTest. It sends HELLO only, verifies the Pi certificate/IP,
  checks the echoed epoch and bounded sample age, and uses the latest-only
  state mailbox. Its JSON labels joint angles as command echo. The executable
  remains diagnostic-only and does not feed the gait runtime.
  A cross-binary pseudo-USB check also pairs the actual Pi bridge and actual
  observer: two Pi-initiated fresh state samples reached the observer with
  increasing IDs, and no target command was sent. No physical Pico was used.
- [x] Add an **observe-only** runtime adapter and cadence test. It consumes
  each async state once, maps the mailbox's conservative lease into a server
  monotonic acquisition timestamp, preserves sample ID and `CommandEcho`
  provenance, and runs fusion only for a new sample. A normal gap between
  state packets keeps the previous sample eligible until its lease expires;
  expiry, duplicate IDs, invalid payloads and disconnects fail closed. The
  adapter's synchronous `read`/`write` methods are permanently disabled, and
  `RobotRuntime` forces `SAFE_IDLE` for this source. This is a library path,
  not an actuation-capable server CLI mode or a powered-hardware claim.
- [x] Add the opt-in Pi-owned async USB work loop and bounded state delivery.
  `--async-drive` selects a distinct `DriveHello`, asks the Pico for the
  target-watchdog and safe-boot grants, checks all outputs disabled, consumes
  an owner-only one-use operator re-arm file, then admits fresh targets. The
  coordinator serializes state/target USB work; `TargetAck::Accepted` means
  queued at Pi, while `AppliedByPico` follows the real Pico ACK and, on first
  arm, enabled-output readback. No legacy/read-only mode can enter this path.
  Host tests use a pseudo-USB Pico only; no real Pi async-drive run yet.
- [x] Add software target expiry and explicit re-arm gates. The Pico's
  opt-in 250 ms watchdog is refreshed only by valid complete targets. It
  disables outputs and relay, releases ownership and latches on expiry;
  state reads/heartbeats cannot extend it. USB-only firmware now also boots
  with outputs off, advertised by a separate safe-boot grant; old watchdog-
  only firmware is rejected. A one-use Pi file and server launch flag are
  required for a new drive session, and the Pi exits after a consumed-token
  session ends. Host tests cover these software transitions.
- [x] Add a non-blocking server driving adapter and runtime gate. Its TLS
  worker preserves state ID/acquisition age, distinct Pi-accepted/Pico-applied
  ACKs, and the original target creation time. The 2 ms bus step never waits
  on Wi-Fi, never replays a stalled control generation, and stops scheduling
  when bus/safety faults arise. It does not treat command echoes as measured
  servo angles. An actual server-adapter/Pi-daemon/pseudo-Pico test passes.
- [ ] Qualify a **physical safe state** for a supported, powered robot. The
  watchdog's torque-off action could cause a standing robot to fall; no
  powered hardware test or mechanical support decision has been made. The new
  firmware is flashed and the rail-off watchdog path passed, but those checks
  do not establish the safety of a powered fall or stop.
- [ ] Run deterministic delay/jitter/reorder, clock-skew, lost-ACK, disconnect,
  USB-unplug and reconnect/re-arm tests. Capture applied-target age and state
  age under load before any servo-powered trial. Direct USB now also requires
  explicit output arming after its safe-boot firmware change; the synchronous
  bridge protocol itself is unchanged.

### Pi-native async qualification checkpoint — 2026-10-01

The current dirty source was copied into a separate, non-service staging tree
at `/home/volly/pico/hexapod-async-qualification-20261001` on the Pi. The
selected USB-only firmware ELF was initially staged there; its SHA256
matched the local build before the later rail-off flash:
`aba0cff9d8beed0d089568b41a0e925482fcbce86c118ff02d031365d92f7f79`.
No command was sent to the attached Pico during this initial build checkpoint.

- The Pi-native Release build initially failed under GCC 12 `-Werror` on a
  `std::vector::insert` false-positive in async framing. Encoding the four
  magic bytes with `push_back` removed the portability warning. The Pi build
  now passes.
- The focused Pi-native async and bridge CTests passed 8/8 against simulated
  serial devices. A further daemon-level fault test passed on both WSL and
  Pi: stale and future-dated targets close the consumed epoch without a Pico
  target, pseudo-USB loss stops the daemon, and restarting without a new
  operator token cannot grant a drive session. These are not physical USB
  unplug or loaded-Wi-Fi measurements.
- The staged tree's first full run lacked the IMU observer's supporting
  `scripts/` and server tools. After staging those test dependencies, the
  complete Pi-native bridge suite passed **13/13**.
- The Pi reported NTP synchronization (offset about 6.3 ms, root distance
  about 17.2 ms at first inspection). Windows initially reported **not
  synchronized**. The user completed an elevated resync on 2026-10-02;
  Windows then reported leap indicator 0, stratum 5 and `time.windows.com`.
  This does not itself establish a production cross-host clock bound.

After fresh user confirmation that the servo rail was physically disconnected
and the robot stable on the ground, a read-only Pico probe reported 18/18
outputs disabled, rail 0.046–0.049 V and 0 A. The previous 2 MiB flash was
backed up to `/home/volly/pico/servo2040-preflash-20261001.bin` (SHA256
`2d56174a5df88cfda334a334b115a1fc459fcb332308819f2366027dfaeeb898`).
OpenOCD programmed the staged USB-only ELF, reported **Verified OK**, and
reset the board. The new firmware granted safe-boot bit 4 under read-only
HELLO and watchdog + safe-boot bits 2|4 when requested; every post-flash
readback remained 18/18 disabled, rail below 0.05 V, current 0 A.

A Pi-local rail-off async session then passed against the **actual USB Pico**:
one target exactly equal to the current command echo was Pi-accepted and
Pico-applied, the enabled-output readback completed, the one-use operator
token was consumed, and a later HELLO received the expected latched watchdog
rejection after targets ceased. Rail voltage at dispatch was 0.049 V. This
does not measure PWM at the fault transition or establish that torque-off is
safe for a powered standing robot. The Pico was left latched until the user
performed a rail-off USB power cycle.

The user then unplugged/reconnected **only the Pico USB cable**, servo rail
still disconnected. The same by-id device reappeared; a true cold-boot probe
returned 18/18 disabled, rail 0.052 V, current 0 A and safe-boot grant 4.
With the rail still off, a second Pi-local run sent 100 identical
unchanged-angle targets at 20 ms spacing. All were Pi-accepted and
Pico-applied. Conservative host-receipt age for target application was
5.89 ms median / 9.90 ms max; state acquisition-to-receipt age was 8.94 ms
median / 15.13 ms max. The watchdog latched after the final target. A rail-off
SWD reset restored diagnostic access; the final probe again showed 18/18
outputs disabled, rail 0.046 V, current 0 A. These are Pi-local/USB figures,
not Wi-Fi latency or physical servo-position measurements.

The first attempt stopped *before any target*: a diagnostic preflight had
requested watchdog capability and then waited through the Pi's 2.2 s startup
quarantine, exceeding the Pico's 2 s host-liveness window. The Pico correctly
latched off. The reusable bench script now preflights with read-only HELLO
(safe-boot grant only); the Pi requests watchdog capability only after its
quarantine. A rail-off SWD reset cleared that first expected latch before the
successful session.

### Cross-host rail-off async bench — 2026-10-02

After the elevated Windows time resync, a bench-only four-timestamp TCP
exchange over the actual host-to-Pi LAN measured Pi-minus-WSL clock offset
within **−5.03 to −2.05 ms** across two best-sample intervals (50 and 100
samples). Median round-trip was 2.50 and 6.41 ms in the two runs; worst
round-trip was **123.46 ms** and 31.40 ms. These are short-run *bounds*, not
a sustained production clock-sync monitor or a latency guarantee. The
Windows time service's root dispersion was still 7.78 s, so the close LAN
offset must not be mistaken for a certified ongoing clock bound.

With the servo rail physically disconnected, a fresh read-only preflight
again verified the rail below 0.5 V and all 18 outputs disabled. A one-use
Pi listener bound to `192.168.1.21` then accepted a mutual-TLS client from
the separate WSL host, using a **10 ms test-only clock uncertainty**. It
received **20 targets at 20 ms spacing**, each exactly equal to the Pico's
current command echo. All 20 had Pi-accepted and Pico-applied acknowledgements.
Conservative host-receipt application age was **7.80 ms median / 16.29 ms
max**; state acquisition-to-host-receipt age was **6.72 ms median / 14.95 ms
max**. The reported rail was 0.046 V. The one-use token was consumed, the
listener exited, and a later HELLO saw the expected watchdog latch. After a
rail-off SWD reset, the final read-only probe again found **18/18 outputs
disabled**, rail 0.052 V and current 0 A. The temporary bench TLS key/cert
were removed from the Pi staging directory. A second one-use cross-host
session sent **100/100 identical targets** at 20 ms spacing, all applied:
application age **7.85 ms median / 11.41 ms max**, state age **7.82 ms
median / 13.68 ms max**, and rail 0.049 V. Its watchdog again latched;
the final rail-off reset/probe found 18/18 outputs disabled, 0.046 V and
0 A. Temporary TLS credentials were also removed from the host. Bench helpers are
`hexapod-pi-bridge/tools/measure_clock_pair.py`,
`bench_async_drive_wifi_server_rail_off.py`, and
`bench_async_drive_wifi_rail_off.py`.

Still open: sustained and interfered loaded-Wi-Fi target/state ages and
clock-drift monitoring; active-session hardware USB-unplug/link-loss timing;
independent emergency stop and powered safe-state decision. The observed
123 ms network outlier already exceeds the 100 ms target lease: a future
stale packet must be rejected and force a stop, not silently obtain a fresh
lease. This short successful rail-off stream cannot qualify continuous
walking or establish that torque-off is safe for a supported robot.
No powered use is authorized by this checkpoint.

### Full-runtime software qualification — 2026-10-02

The existing real adapter/Pi-daemon/pseudo-Pico test was registered as a
CTest. A new software-only CTest now launches the **actual `hexapod-server`
interactive runtime**, Pi daemon and virtual USB Pico over mutual TLS. It
sends refreshed local `motion.set` STAND commands, verifies multiple real
runtime targets and output-enable readback, then sends SAFE_IDLE and requires
the one-use Pi session to close. Both cross-binary tests passed five repeated
runs. No physical port, sensor or motor is opened by this test.

This test found two startup defects that adapter-only tests could not see:

- Accepted `motion.set` was immediately replaced by the interactive runner's
  no-controller SAFE_IDLE fallback. It now owns a 250 ms refresh lease,
  shorter than the 300 ms intent safety timeout; an unrefreshed stream returns
  to SAFE_IDLE. Command-channel unit coverage checks acquisition and expiry.
- The first deliberately empty async bus seed latched `BUS_TIMEOUT` before
  the Pi's first state could arrive. Driving startup now remains **inhibited**
  for at most one second while awaiting that first sample. An invalid sample,
  transport fault or elapsed deadline takes the ordinary latched safety path
  and closes the one-use Pi session. Runtime tests cover both fault and timeout.

Additional software-only tests reject a future-dated HELLO and a missing
Pico-applied ACK at the server, and a missing actual Pico USB ACK at the Pi.
These augment existing stale/future-target, USB-loss and consumed-token tests.
The Pi fault suite now also drops the authenticated network owner and verifies
that the consumed, one-use session closes without a new arm token.
An optional **30-second** full-app/virtual-Pico STAND soak applied 1,404
targets, acquired 1,409 states and closed the one-use session after SAFE_IDLE;
the maximum virtual target gap was 22.38 ms. This is not loaded Wi-Fi or a
physical servo measurement. The full verification suite and longer
fault/latency soak are not yet green;
this is not powered qualification.
The [software deployment preparation](PI_ASYNC_DEPLOYMENT_PREPARATION.md)
records credential, clock, firewall, service and operator-authorization
boundaries without installing or enabling an actuation service.

The root `scripts/verify.sh` attempt built successfully and ran all 117
selected server tests: **115 passed, 2 failed**. The failures were
`imu_physics_velocity_fault_campaign` (unexpected baseline source quarantine)
and `physics_feedforward_stand_quiescence` (a marginal feedforward score
comparison); neither test or its production path was changed by this async
batch, but the root run is **not green**. Both passed when rerun individually
on the same binaries. Because the root script stopped at the server failure,
the remaining suites were run separately: Servo 2040 firmware host tests 3/3,
ESP bridge host test 1/1, Pi bridge tests 15/15, and the nominal server
scenario smoke completed successfully. Do not claim a clean root verification
until the red checks are understood and a full run passes.
A second complete root attempt passed **116/117** server tests: the IMU
campaign passed, but the same feedforward stand comparison failed again.
The server test itself documents a pre-existing command/measurement joint
convention bias that dominates its score. The async-link files do not change
that stand feedforward path. The two root attempts therefore remain red even
though every async-specific test passed; the feedforward gate needs its own
measurement audit before this campaign can claim a clean root run.

**2026-10-03 software follow-up:** that audit found the feedforward test's
iterations-only bridge constructor was selecting legacy PGS, which collapsed
the standing robot and created the apparent large joint bias. The test now
selects the production proximal solver and checks bounded standing behaviour;
feedforward remains default-off because it did not improve steady tracking.
The synthetic IMU live campaign now averages acceleration across each 50 Hz
acquisition interval instead of aliasing one 5 ms physics frame. Fault
thresholds were not relaxed. A full `scripts/verify.sh` then passed: 117/117
server, 3/3 Servo 2040 host, 1/1 ESP host, 15/15 Pi bridge host, plus scenario
smoke. This does not qualify powered driving or replace physical safety checks.

**2026-10-03 clock/lease batch:** the authenticated async-driving server now
derives a conservative relative-clock bound from the DriveHello round trip and
refreshes it on `Accepted` target ACKs. It refuses a target when the bound
exceeds the operator budget or its last measurement is over one second old.
Both ends close their one-use session on a local wall-clock step beyond the
configured allowance. Every transmitted target lease is shortened by the
server's full measured bound, even if the Pi was configured optimistically;
the 100 ms nominal lease is not extended. Periodic link-health logs expose
clock, state, target queue and ACK ages and counters. A new software-only
virtual-Pico test drops the 60th target reply: the Pi closes at the original
work/target deadline, no later target reaches the virtual Pico, and the server
enters its safety fault. A separate uninterrupted 30-second virtual-Pico run
applied 1,411 targets with a 22.35 ms maximum gap. These are not representative
interfered Wi-Fi or powered-robot tests. See
[PI_ASYNC_DEPLOYMENT_PREPARATION.md](PI_ASYNC_DEPLOYMENT_PREPARATION.md).
The full `scripts/verify.sh` for this batch passed 117/117 server, 3/3 Servo
2040 host, 1/1 ESP host, 16/16 Pi bridge and scenario smoke.

No powered actuator test or qualification is implied by the rail-off tests.
In particular, clearing a software queue cannot recall a USB command already
in flight; reconnect must wait for the previous Pico owner to expire, drain
old bytes and require an explicit new arm decision.

## Outcome and boundaries

Deliver two explicit ways to control the same Servo 2040 client:

- Direct USB CDC from a Linux server for bench development.
- Wi-Fi between a separate Linux server and an on-robot Raspberry Pi 5, then
  USB CDC from Pi to Servo 2040. ESP32-S3/UART remains an alternative, not
  the selected deployment.

The server chooses a single link at launch. The client may listen on both
physical ports but only one successful, versioned handshake owns actuators
at a time. Keep `hexapod-common` framing and command semantics, servo wire
order, safety supervision and simulation backends intact unless a specific
test demonstrates a needed change. The Pi is a bridge and future sensor hub,
not a source of autonomous gait, replacement heartbeats or cached commands.

## Pi 5 decision and current batch — 2026-09-26

- [x] User selected Raspberry Pi 5 instead of FNK0104N as the robot bridge.
  Keep the control server off-robot; use Wi-Fi → mutual TLS → Pi → USB CDC.
- [x] Add standalone `hexapod-pi-bridge/`, sharing the frame/session policy in
  `hexapod-common`, not a second motion protocol implementation.
- [x] Bound handshakes/read/write behavior, require mutual authentication,
  validate complete CRC/age records before USB, refuse additional owners,
  and clear partial/queued bytes on disconnect. Startup also waits 2.2 s for
  a previous Pico owner to expire. No heartbeat synthesis or target replay.
- [x] Default to diagnostics-only. Bridge `--allow-actuation` only permits
  traffic; server re-arm and disabled-at-boot client remain separate requirements.
- [x] Add exclusive USB-device locking, stable by-id selection, key-permission
  validation, USB-loss exit and supervised-service templates. No service has
  been installed or started on a Pi.
- [x] Release WSL build plus shared-policy and real-daemon TLS/pseudo-USB
  CTests pass: HELLO/ACK, fragmentation, stale replies/requests, no client cert,
  wrong client CA, second-owner rejection, default motor rejection, permitted
  target transport, response failure, reconnect/partial discard and USB unplug.
  Additional negative tests cover exclusive USB process locking, permissive
  private-key permissions, invalid CLI values and TLS 1.2/1.3 forwarding.
  The server's four focused
  transport/CLI/ownership CTests and shared ESP host tests pass. ESP-IDF's
  default and secure production test builds remain intact after extracting
  the common session policy. Client firmware's three host CTests also pass.
- [x] Add the Pi host tests to `scripts/verify.sh`; the full physics-inclusive
  script was not run for this transport-only batch. Service-template syntax
  checking reported only the deliberately uninstalled binary; no unit was
  installed or enabled.
- [x] Native Pi OS build, actual Servo 2040 servo-off protocol bench, and
  diagnostics-only mutual-TLS Wi-Fi read path (details above). This is not a
  powered or actuation-capable qualification.
- [ ] Measure and approve power: Pi supply, USB logic load, sensor power,
  Servo 2040 logic/servo separation, backfeeding and emergency-stop wiring.
  Pi 5 guidance recommends 5 V / 5 A; downstream USB is a shared 600 mA budget
  unless a suitable supply is detected/configured, then 1.6 A. USB logic power
  is not servo motor power.
- [ ] Deploy robot-specific certificates, service account, firewall and clock
  synchronisation. Linux key permissions do not protect against physical/root
  compromise; ESP NVS/eFuse provisioning does not apply to this Pi service.
- [ ] Run Wi-Fi interference, USB unplug, Pi reboot/crash, server crash,
  dual-server, clock skew, stale target and explicit re-arm physical tests.
- [ ] Measure applied-target age and bus misses before powered trials. Initial
  direct-USB and Wi-Fi read RTTs are recorded above; they already exceed the
  current 2 ms synchronous bus period over Wi-Fi. The 100 ms ingress bound is
  not a measured applied-target-age guarantee.

The Linux batch does **not** close physical readiness. Manufacturer references:
[Pi setup/power](https://www.raspberrypi.com/documentation/computers/getting-started.html),
[Pi USB power](https://www.raspberrypi.com/documentation/computers/raspberry-pi.html),
[Servo 2040 power separation](https://shop.pimoroni.com/products/servo-2040).
Build, credentials, CLI and deployment: [Pi bridge README](../hexapod-pi-bridge/README.md).

## Sensor hub follow-on (local IMU acquisition implemented; ingress open)

- [x] Start USB bench with the connected Yahboom IMU. New-family `7E 23`
  stream verified at 115200 baud, ~25 Hz; 10 s read-only capture has 996 valid
  packets with no checksum/non-finite failures. Track qualification in
  [HARDWARE_IMU_CAMPAIGN.md](HARDWARE_IMU_CAMPAIGN.md).
- [ ] Confirm exact IMU revision and select LiDAR; qualify power/interfaces.
- [x] Separate continuous Linux/Pi IMU acquisition: receive-only descriptor,
  fixed 115200 decoding, per-channel freshness, stream/epoch/sequence identity,
  bounded output and host fault/reconnect tests. See the
  [reader runbook](../hexapod-pi-bridge/README.md#continuous-linuxpi-imu-reader)
  and [IMU campaign evidence](HARDWARE_IMU_CAMPAIGN.md#continuous-linuxpi-reader--2026-09-29).
- [ ] Qualify the reader on the physical Pi/USB module, including by-id identity,
  modem-line behavior, exclusive ownership and sustained acquisition.
  The user allowed an IMU-only Pi bench on 2026-09-30: a 12 s read-only run
  captured 1,196 checksum-valid frames; a 60 s repeat captured 5,984. All
  channels were fresh immediately before each stop, with no output drops.
  The generic CH340 by-id name is not unique-device qualification.
  Sustained/fault testing, physical deployment and estimator qualification
  remain gated; powered-robot work remains deferred.
- [x] Independent observe-only mutual-TLS IMU transport, pinned sensor
  certificate, bounded latest-state/poll protocol and server-host visualiser
  display; host recorded/simulated tests only. See
  [IMU_OBSERVATION_PROTOCOL.md](IMU_OBSERVATION_PROTOCOL.md). No motor link or
  estimator input changed; live Pi-to-server observation remains untested.
- [ ] Establish acquisition timestamps, clock mapping, sequence/validity/age,
  frames and sensor-to-body extrinsics; define versioned server sensor ingress,
  not a rewrite of Pico state packets.
- [ ] Add LiDAR acquisition/transport so scans cannot block actuator traffic;
  IMU observe-only transport is separate already. Distinguish sensor-loss from bus-loss.
- [ ] Test stale samples, gaps, clock jumps, unplug, reconnect and mount-axis
  errors before estimator/navigation use; preserve simulator regression inputs.
- [ ] Connect sensors to estimator/local-map seams after recorded-data and
  physical orientation/range tests pass.

## Phase 0 — bench and contract decisions (ESP history retained)

- [x] Confirm Freenove FNK0104N as the ESP32-S3 board. The published
  3.5-inch schematic shows `P2` UART: pin 4 RXD0 (GPIO44), pin 3 TXD0
  (GPIO43), pin 2 ground, pin 1 switched +5 V.
- [ ] Verify connector orientation, signal voltage, power behavior and USB
  flashing/debug path on the physical board before wiring. Keep `P2` pin 1
  disconnected from Servo 2040 logic.
- [x] Identify the Servo 2040 candidate pins: its Qw/ST GPIO20/21 can be
  re-muxed from otherwise unused I2C to UART1 TX/RX. This excludes using
  Qw/ST I2C in the same build. Physical connector, pull-up, power-sequencing
  and simultaneous USB/UART checks remain open.
- [ ] ESP alternative only: decide how UART0 boot/download/console bytes are isolated from framed
  robot traffic on `P2`; test ESP boot/reset while the client is connected.
- [ ] Document wiring, common ground, power isolation, servo-rail brownout
  behavior and a physical, Wi-Fi-independent emergency stop. Test without
  attached servos before connecting the motor supply.
- [x] Software topology: Linux server connects to ESP IPv4; mutual TLS authenticates
  both peers, including an ESP IP SAN check. Encrypted NVS images hold Wi-Fi,
  NTP and TLS credentials. Production listener requires hardware secure boot,
  flash encryption and a valid clock. Credential issuance, rotation and key
  custody remain a physical-deployment decision. No unauthenticated motion
  socket is permitted in a physical trial.
- [ ] Record measured USB baseline: bus-period misses, command/ACK/state RTT
  p50/p95/p99/max, applied-target age, startup and recovery, idle traffic.
  Run the same measurements across a representative Wi-Fi link with interference.
- [ ] Decide the physical loss-of-link deadline and safe servo/relay action
  from supported-robot tests. The present 2 s client timeout is a baseline to
  replace or justify, not the new acceptance limit.

Exit: wiring and safety decisions are signed off; a latency budget and
bench-only acceptance thresholds are recorded. No gait testing yet.

## Phase 1 — dual-port Servo 2040 client

- [x] Add independent USB CDC and UART1 byte streams and frame buffers in an
  opt-in `HEXAPOD_CLIENT_ENABLE_AUX_UART` build. Replies go only to the source
  port; the default USB build remains unchanged for physical use.
- [x] In the opt-in build only, remove the USB-connect wait and keep actuator
  output disabled at boot. It is bench-only until the server sends an explicit
  re-arm after targets and calibration are prepared.
- [x] Add single-owner handshake arbitration and busy rejection in firmware.
  Native tests cover interleaved partial frames, invalid HELLO, alternate-port
  target/heartbeat/KILL, timeout release and new HELLO.
- [x] Add an opt-in server arm sequence: after a successful hardware-state read
  and acknowledged full joint target, send `SET_SERVOS_ENABLED`; never re-arm
  automatically after a new `HELLO`. The CLI flag is
  `--arm-servos-after-first-target` and is valid only in serial runtime mode.
  The default USB client may already enable servos at boot, so this flag is
  meaningful for the opt-in disabled-at-boot firmware, not a safety retrofit
  for legacy firmware. A reconnect requires an operator re-arm request or
  server restart, not just renewed traffic.
- [ ] Qualify the physical UART path and the exact re-arm/stop policy.
  Extend ownership beyond a port to a connection/session epoch on the ESP and
  server; define how `KILL`, disconnect and reset release ownership.
- [x] Native tests show only decoded known owner commands refresh liveness;
  invalid CRC and alternate-port traffic cannot renew it. The ESP must not
  generate owner heartbeats, and physical link-loss timing remains untested.
- [ ] Expose boot/owner/link-loss/re-arm diagnostics to tests and operators.

Tests: native firmware dual-endpoint harness plus on-board USB/UART loopback.
Inject simultaneous `HELLO`s, wrong protocol version, CRC errors, partial
frames, a second-owner target, cable removal, client reboot, long silence and
reconnection. At every step assert one owner, no replayed target and the
documented servo/relay safe state.

## Phase 2 — server link selection

- [x] Add a bounded TCP `IPacketEndpoint` under the existing
  `SimpleHardwareBridge`/`BridgeLinkManager` protocol seam for **127.0.0.1
  bench tests only**. It preserves framing across fragmented/coalesced socket
  reads, has bounded connect/read/write waits, and disconnects on read timeout.
  A loopback CTest also drives the existing bridge through HELLO, state read,
  target and explicit servo-enable against a fake peer.
  This is not a remote Wi-Fi endpoint or an authentication mechanism.
- [x] Add `--hardware-link usb|tcp-loopback|wifi`; USB remains default.
  `wifi` requires a numeric IPv4 host, port, CA, Linux client certificate
  and owner-only private key. The loopback mode remains local-only.
- [ ] Reject invalid/mixed options at startup. Log chosen transport, remote
  identity, connection state, errors, RTT and target age without logging
  Wi-Fi secrets. Direct USB remains the default until wireless gates pass.
- [ ] Make read/write deadlines bounded. A timeout must enter existing server
  bus/safety fault handling; it must not be reported as a healthy sample.

The authenticated transport builds and has a local mutual-TLS loopback test.
It does **not** establish physical safety qualification; no Wi-Fi
motor-control listener has been used on hardware.

Tests: mock packet endpoint and loopback socket for normal traffic, malformed
frames, version mismatch, ACK sequence mismatch, fragmentation, coalescing,
timeouts, server restart and a busy second connection. Existing direct-USB
transport tests must remain green.

## Phase 3 — ESP32-S3 bridge (alternative, not Pi deployment)

- [x] Add `hexapod-esp32-bridge/` as a standalone ESP-IDF project for the
  confirmed FNK0104N. Network listening defaults off. A separate,
  unauthenticated TCP mode is explicitly labelled servo-off bench-only.
  The portable frame/session core has native CTest coverage. ESP-IDF v5.5.5
  is now installed in WSL and both listener-off and opt-in bench builds pass.
  Bench firmware instantiates a no-actuation policy: even if its insecure
  listener is enabled, it refuses target, servo-enable, calibration,
  mid-position and relay writes.
- [x] In the portable core, forward complete CRC-checked request/response
  frames without creating Pico ACKs, state reports or host heartbeats. One
  request may be in flight; response seq must match. On disconnect or Wi-Fi
  epoch change, clear bytes and wait beyond the Pico's current 2 s owner
  timeout before another HELLO. Hardware timing and UART ROM-output tests
  remain open.
- [x] Build with ESP-IDF v5.5.5 and inspect the generated image: the default
  listener-off app image is about 211 KiB in a 1 MiB factory partition.
  The bench listener also cross-compiles, but the final build is listener-off.
- [ ] Test UART loopback on the actual FNK0104N with servos and motor supply
  disconnected. No board has been flashed or electrically tested yet.
- [x] Implement mutual-TLS single-server access, Wi-Fi/IP reconnect and epoch
  reset, encrypted-NVS provisioning helper, valid-time gate, bounded command
  age, and remote Linux transport. Insecure bench mode remains no-actuation.
  The secure profile build is checked only with a disposable signing key;
  no board has been flashed or eFuses changed.
- [ ] Qualify signed-image flashing, key partition handling, credential
  rotation, secure-boot and flash-encryption state on an actual board under
  a separately approved procedure. Test wrong CA/cert/IP, late target,
  reconnect, and attempted second server with motor supply disconnected.
- [ ] Verify ESP reset and power loss cannot source unsafe UART levels or
  leave the Pico believing an old server still owns it.

Tests: hardware-in-loop packet exchange and fault injection (packet loss,
latency spikes, Wi-Fi outage, AP restart, UART unplug, ESP reboot, Pico reboot,
server crash and duplicate server). Assert no old joint target is applied
after reconnection and no inactive endpoint takes over mid-motion.

## Phase 4 — physical readiness, staged

1. [ ] No servos attached: protocol and transport soak, including reconnect
   and log correlation across server, ESP and Pico.
2. [ ] Servo power isolated / legs unloaded: calibration, commanded positions,
   measured state and e-stop. Verify watchdog/safe-state behavior with power.
3. [ ] Supported chassis, low-energy stand: verify voltage/current, joint
   order/sign, contact sensing, command age and every loss-of-link path.
4. [ ] Tethered direct USB gait first; then wireless gait at the same conservative
   command envelope. A person remains able to actuate the independent e-stop.
5. [ ] Repeat runtime/locomotion and safety tests under realistic Wi-Fi
   interference, long soak, battery sag and normal operator switching. Do not
   promote wireless by loosening established gait or safety gates.

Every stage records date, tree revision, board/firmware revisions, wiring
revision, server config, network conditions, latency distribution, longest
stale-target age, fault behavior, result and rollback procedure.

## Non-negotiable acceptance gates

- Exactly one actuator owner; no alternate-port command is applied, including
  during races and reconnection.
- No motor output before valid ownership/arming; every tested loss of Linux,
  Wi-Fi, ESP, UART or USB reaches the agreed safe state within its measured
  deadline. The independent e-stop works even when firmware/network fails.
- No stale target, queued burst or old-session frame is applied after a link
  returns. A new owner requires explicit re-arm.
- Protocol version, CRC, sequence and calibration/servo mapping remain correct
  on both links. Direct USB remains usable without the ESP powered.
- Bus/safety health becomes invalid on a failed hardware read, not silently
  successful because the bridge last saw a state packet.
- Normal and stressed Wi-Fi target age, RTT and missed-bus counts fit the
  Phase 0 measured budget. If they do not, stop and revise the control/transport
  design; do not only lengthen fault timeouts.
- No unattended floor walking until all powered and fault-injection stages pass.

## Open issues / decision log

| Decision | Current position | Closure evidence |
|---|---|---|
| Robot cable | Selected: Pi USB → Servo 2040 USB CDC. ESP UART remains an alternative. | USB enumeration, stable path, logic power and backfeed tests. |
| Bridge board | Pi 5 selected; Pi-native build and non-actuating Pi/USB/Wi-Fi read path pass. FNK0104N code retained. | Power-isolation, e-stop and powered safety qualification. |
| Server Wi-Fi transport | Linux connects to Pi over mutual TLS; IP SAN and a 100 ms authenticated ingress-age limit. Two read-only bench sessions passed; direct USB stays default. | Clock synchronisation, representative RTT/jitter, target age, bus misses and fault tests. |
| Fail-safe | Current ACTIVE no-packet timeout is 2 s and cuts servo power/relay. This may cause a fall. | Supported-robot safe-state experiment and independent e-stop test. |
| Loop cadence | Current hardware config requests 2 ms; diagnostic Wi-Fi read RTT p50 8.21 ms and p99 10.23 ms, versus direct USB p50 1.94 ms and p99 1.96 ms. It does not meet the synchronous bus period in this bench. | Correct clock skew; non-actuating bus-miss/target-age census, then decide where time-critical scheduling belongs. |
| Automatic failover | **Disabled by design.** CLI chooses one server link; Pico ownership changes only after safe release and explicit re-arm. | Dual-port contention/reconnect tests. |

Related sources: [FIRMWARE.md](FIRMWARE.md),
[EXTENDING_IO_AND_HARDWARE.md](EXTENDING_IO_AND_HARDWARE.md),
Freenove [FNK0104 model list](https://docs.freenove.com/projects/fnk0104/en/latest/fnk0104/codes/MAIN/Freenove_ESP32S3_Display.html)
and [3.5-inch schematic](https://github.com/Freenove/Freenove_ESP32_S3_Display/blob/main/Schematic/3.5inch_ESP32-S3_Display_Schematic.pdf),
Pimoroni [Servo 2040 schematic](https://cdn.shopify.com/s/files/1/0174/1800/files/servo2040_schematic.pdf?v=1648817752),
`hexapod-client/firmware_boot.cpp`, `hexapod-client/command_dispatch.cpp`,
`hexapod-server/src/hardware/bridge_link_manager.cpp`.
