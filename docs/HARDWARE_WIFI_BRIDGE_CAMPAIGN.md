# Off-robot server and Wi-Fi bridge campaign

Started: 2026-09-24. Updated: 2026-10-06. Status: **Pi 5 selected; opt-in async targets passed Pi-local and cross-host Wi-Fi/USB tests with the actual Pico and the servo rail disconnected. Relative-clock/lease preflight and a virtual-Pico fault soak are software-tested, and the present WSL–Pi clock bound is below 4 ms. Powered safe-state choice, sustained loaded-Wi-Fi timing and physical fault qualification remain open. Do not use for powered driving yet.**
Architecture and current-code audit: [HARDWARE_LINK_ARCHITECTURE.md](HARDWARE_LINK_ARCHITECTURE.md).
First-power gates and operator stop procedure:
[FIRST_POWERED_BRINGUP.md](FIRST_POWERED_BRINGUP.md).
Base checkpoint: `49c5c80` on `main`. This campaign does not certify the
physical robot for walking.

Software-only preparation on 2026-10-06 added an **uninstalled** manual
async-drive unit template, separate from the deployed diagnostics unit. It
has `Restart=no`, the existing firewall dependency, a fresh one-use token
requirement and no boot-enable section. The example clock allowance is zero,
so it cannot start a drive session as supplied. Package and virtual-Pico
tests pass; installation, token issuance and powered use remain deferred until
the physical safe-state and operator procedure are approved.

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

At this 2026-09-30 checkpoint this was a **partial USB/logic bring-up only**. Zero contact bits do not qualify
the foot sensors; zero angles are not measured joint feedback. The flashed
firmware variant and startup servo-output state remain unverified. The default
USB firmware in current source enables servo outputs after USB connection;
diagnostics-only Pi bridge mode cannot override that. Do not connect servo
power on this evidence. The robot-specific TLS certificates, service account,
firewall, actual Wi-Fi path, emergency stop, power isolation, link-loss behavior,
and supported powered tests were still open. Later diagnostics installation and
clock repair are recorded below; powered qualification remains open.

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
enable actuation to mask this mismatch. At this bench checkpoint,
robot-specific credentials, host/Pi clock synchronisation, firewall,
power/isolation and fault tests remained open; see the later deployment and
clock entries for their current status.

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
- [x] Install robot-specific leaf certificates, non-login service account and
  diagnostics-only Pi unit. The `raspberrypi.ultrahub` DNS-SAN identity was
  installed and verified on 2026-10-05. The unit is `static`/inactive; no
  actuation-capable unit is installed. Linux key permissions do not protect
  against physical/root compromise; ESP NVS/eFuse provisioning does not apply
  to this Pi service.
- [x] Install the narrow bridge-port firewall and pass a rail-off TLS/read-only
  trial. Only the chosen control-host DHCP address `192.168.1.15` is allowed
  on TCP 9872; the rule fails closed if that address changes. The bridge was
  stopped after the trial. No actuation command was sent.
- [ ] Move the CA private keys to safe offline storage; the current archive on
  WSL is owner-only but unencrypted. Verify DNS, DHCP allowlist, certificate
  validity, firewall and inactive service state before another diagnostic run.
  `.local` still does not resolve in WSL.
- [ ] Establish a repeatable clock-health preflight and sustained bound. The
  Windows/WSL time-service repair on 2026-10-06 brought three current-session
  WSL→Pi 100-sample bounds below 4 ms; that is not a persistent guarantee.
  Recheck after sleep/resume and before every robot trial. Powered fail-safe
  qualification remains separate and open.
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

- [x] Prepare a rail-off, read-only contact-switch census for the replacement
  Servo 2040: require safe-boot capability, disabled outputs and low measured
  rail, then capture six binary/analog channels while each switch is pressed.
  Host-only fault tests and the first live read on the replacement board pass.
- [x] Verify and flash the replacement board's safe-boot firmware after
  physical rail-off/support confirmation. UF2 SHA-256 was verified on the Pi;
  board re-enumerated as Pico USB CDC. Read-only preflight reports safe-boot
  capability, all 18 outputs disabled, rail about 0.06 V and zero rail current.
- [x] Verify all six switch channels in plug-in order with the servo rail off.
  The user found and corrected two swapped wires that caused Servo 2040 resets
  when one switch was pressed. After the repair, the 60-second, 100 ms capture
  completed all 600 samples without USB reset. Presses 1–6 each raised only
  corresponding firmware sensor index 0–5 and each returned low. Pressed
  voltages were 3.270–3.299 V; released voltages were at most 0.031 V, far
  from the firmware's 1.0 V threshold. One sample spanned switch 4's release
  and was marked incoherent, as intended; all 599 others were coherent. The
  rail median was 0.063 V and peak 0.322 V, with no reported rail current;
  the peak was an uncharacterised rail-off transient. The final independent
  preflight measured 0.060 V,
  zero current and 18 disabled outputs. Raw capture:
  `/home/volly/contact-switches-20261007-wiring-fixed.jsonl` on the Pi.
  A read-only ADC-mux follow-up on 2026-10-07 compared the within-firmware
  full-state voltage read with three separate voltage reads while connector
  5 / R1 was held for 119 of 250 scans. All remained at or below 0.069 V;
  maximum scan-versus-later difference was 0.0115 V. The earlier 0.322 V
  excursion did not recur, and final rail-off preflight remained 18 outputs
  disabled / 0.066 V / zero current. No firmware ADC timing change was made;
  the earlier slowly decaying excursion is still not electrically explained.
  The owner has chosen not to investigate it further now. Ordinary physical
  supply/cutoff checks remain required by the first-power procedure.
- [x] Confirm the physical foot-to-connector mapping with the owner: connectors
  1–6 are **R3, L3, R2, L2, R1, L1**. The post-repair one-at-a-time census
  established connector N → Pico sensor index N−1, and the firmware writes
  that index unchanged into the protocol. `HardwareStateCodec` copies protocol
  contact index unchanged into `RobotState`; the `LegID` enum and server
  geometry use the same R3/L3/R2/L2/R1/L1 order. A one-hot six-case transport
  test now protects this mapping. No targets or powered movement were part of
  the switch census. Loaded-contact behavior remains untested.
- 2026-10-07 Pi inspection: bridge service inactive. At boot GPIO14/15 had no
  UART function and `/dev/ttyAMA0` was absent; `/dev/serial0` points to the
  Pi 5 debug UART (`ttyAMA10`). `dtoverlay uart0-pi5` was applied **at runtime
  only**; GPIO14/15 then mapped TXD0/RXD0 and the checked preflight passed.
  The overlay was removed after capture: GPIO14/15 are inputs again and
  `/dev/ttyAMA0` is absent. Boot configuration has not been changed. The
  MTF-02P is wired but not mounted.
- [x] Prepare MicoAir MTF-02P software-only Micolink decoding and a separate
  receive-only Linux capture. Synthetic frame/PTY tests cover fragmentation,
  checksum/length recovery, raw status retention, flow height scaling, device
  time rollover/reversal, freshness, and no serial writes. Output is local,
  sensor-frame and explicitly unqualified; the actuator daemon and estimator
  are unchanged. [Reader and protocol limits](../hexapod-pi-bridge/README.md#mtf-02p-software-only-acquisition).
- [x] Identify live MTF-02P UART output on Pi 5 GPIO14/15, using the temporary
  `uart0-pi5` overlay and receive-only capture. The module emits MSP v2
  `$X<` frames, IDs `0x1F01` range and `0x1F02` optical flow—not Micolink.
  A CRC-checked MSP decoder was added. A 10-second read decoded 481 range and
  481 flow packets (~48 Hz each) with zero parser errors; range was 64–66 mm,
  flow quality 65–68 and raw motion zero while off-robot. This is below the
  published 80 mm optical-flow working-distance minimum, so it does not
  qualify velocity. The JSONL capture remains on the Pi at
  `/home/volly/mtf02p-bench-20261007.jsonl`.
  The Pi GPIO preflight fails closed on wrong pin mux, missing/unreadable tty,
  serial console or active getty. Electrical TX level was user-confirmed safe,
  not independently measured by this software test.
- [ ] Qualify the MTF-02P for body velocity and decide permanent UART setup.
  An offline capture analyser now reports cadence, gaps, range and flow
  quality for Micolink without setting a pass threshold or publishing body
  velocity; the MSP path currently reports host freshness and raw units only.
  Qualify mounting
  axes/signs, flow status/quality, motion compensation, timestamp delay,
  uncertainty, surface/range limits and fault recovery before any body-velocity
  or navigation use. No sensor service installation yet.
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
| Server Wi-Fi transport | Linux connects to Pi over mutual TLS; the current robot identity uses a DNS SAN and a 100 ms authenticated ingress-age limit. Robot-specific credentials and diagnostics-only service are installed; rail-off read-only sessions passed. Direct USB stays default. | Offline CA-key storage, fresh/sustained clock bounds, representative RTT/jitter, target age, bus misses and physical fault tests. |
| Fail-safe | Current ACTIVE no-packet timeout is 2 s and cuts servo power/relay. This may cause a fall. | Supported-robot safe-state experiment and independent e-stop test. |
| Loop cadence | Current hardware config requests 2 ms; diagnostic Wi-Fi read RTT p50 8.21 ms and p99 10.23 ms, versus direct USB p50 1.94 ms and p99 1.96 ms. It does not meet the synchronous bus period in this bench; the opt-in async path avoids making each bus step wait for this RTT. | Loaded-Wi-Fi applied-target-age and missed-bus census; do not infer an applied-age guarantee from the read RTT or repaired clock. |
| Automatic failover | **Disabled by design.** CLI chooses one server link; Pico ownership changes only after safe release and explicit re-arm. | Dual-port contention/reconnect tests. |

Related sources: [FIRMWARE.md](FIRMWARE.md),
[EXTENDING_IO_AND_HARDWARE.md](EXTENDING_IO_AND_HARDWARE.md),
Freenove [FNK0104 model list](https://docs.freenove.com/projects/fnk0104/en/latest/fnk0104/codes/MAIN/Freenove_ESP32S3_Display.html)
and [3.5-inch schematic](https://github.com/Freenove/Freenove_ESP32_S3_Display/blob/main/Schematic/3.5inch_ESP32-S3_Display_Schematic.pdf),
Pimoroni [Servo 2040 schematic](https://cdn.shopify.com/s/files/1/0174/1800/files/servo2040_schematic.pdf?v=1648817752),
`hexapod-client/firmware_boot.cpp`, `hexapod-client/command_dispatch.cpp`,
`hexapod-server/src/hardware/bridge_link_manager.cpp`.

### Main-hub production-TLS rail-off async remesure — 2026-10-14

**Bounded screen passed; not powered-driving qualification.** Operator freshly
confirmed physical rail OFF/support. After reconnecting and rebooting the Pi
failed to restore USB, the authorized SWD reset reached both cores but still
did not restore enumeration. Read-only USB registers showed controller/pull-up
enabled. Replacing the USB cable restored the expected board
`usb-Raspberry_Pi_Pico_E66598541B622B33-if00`; this strongly implicates the
previous cable/connection, not a proven particular electrical defect. No flash.
Initial preflight:18 outputs disabled,0.0603 V,0 A, protocol4/safe-boot grant.
Pi direct20 full-state reads:1.920–2.909 ms,86-byte payloads, no actuator writes.

The new C++ `probe_async_link_rail_off` uses the real server `AsyncDriveBridge`
and installed role-separated trust/hostname validation. It sends only current
command echoes; positions are **not measured servo feedback**. Real async
arming temporarily enables PWM outputs, with physical rail OFF throughout.
No relay command, deliberate pose change or powered movement. Pi source runs
were transient20 s bounded units, no restart, fresh owner-only one-use tokens,
explicit replacement device, unchanged9872 firewall allowlist from192.168.1.15.
Main-hub preference and power-saving ON retained; no installed drive service.

#### What the diagnosis changed

The first C++ probe incorrectly waited for each applied ACK before submitting
another target. That created a synchronous producer atop a20 ms independent
dispatcher: target queue age increased, and conservative lease margins made
the live stream expire. A loopback virtual board was too fast to expose this.
Corrected **bench only** to independent4 ms production with latest-only handoff,
as the real server control loop already does. No change to production scheduling,
100 ms validity,50 ms uncertainty ceiling, firmware250 ms watchdog or servo model.
Goal100 applied can drain up to two previously queued/in-flight echoes without
renewing their creation times. Live result was101 applied from500 submissions.

Clock settings are separate measurements, not a universal preset. Short SSH
clock probes varied (best12.31..14.64 ms then0.53..2.87 ms), while authenticated
DriveHello bounds included USB handshake processing.20 ms server budget rejected
21.778/25.394 ms measured bounds **before any target**; failures are retained.
The bench subsequently used30 ms server admission/continuity allowance and
20 ms Pi uncertainty, with actual measured sender bound always subtracted from
the100 ms wire lease. These are temporary per-run inputs, **not promoted defaults**.
Never copy them to deployment or claim sustained clock qualification from a
good sample. Runtime guard and one-use fault behaviour remain unchanged.

#### Live result

| Signal | Result |
| --- | ---: |
| Requested minimum / actual applied targets |100 /101 |
| Latest-only producer submissions / cadence |500 /4 ms |
| States explicitly validated by probe |96 |
| Server total state receives at fault |98 |
| Maximum conservative state age observed |15.544 ms |
| Maximum observed applied-ACK gap |25.545 ms |
| Fault after producer stop, including queued drain |38.201 ms |
| Hello bound / total round-trip |26.720 /7.761 ms |
| Captured1 s health ACK RTT samples (not all ACKs) |3.217 /3.468 ms |
| Expired target (250 ms old /100 ms lease) |Rejected |
| Expired-injection close time |3.308 ms |
| Expired-injection accepted/applied ACKs / Pico target writes |0 /0 |

Successful source logs contain101 target requests and matching application
acknowledgements. Expired source logs contain only HELLO/output/state reads,
an ingress with zero remaining lease, then `invalid-or-expired-target`; no
Pico target or enable request. Starvation closes `async-work-or-target-deadline`;
server observes TLS closure with101 accepted/applied ACKs. Both sessions consumed
their token and exited0, with expected watchdog-latched NACK confirmed afterwards.
Watchdog timing under load was not measured; latch confirmation is not a
powered fall-safe test. Final supervised reset/preflight:18 outputs disabled,
0.05743 V,0 A. No target/relay command after that readback.

#### Failed attempts and rejected interpretations retained

- 01: temporary `ProtectSystem=strict` sandbox prevented deleting the re-arm
  token. Refused before targets; added writable access **only** to its test token
  directory. The installed drive template's StateDirectory already supplies
  its writable state; no installed service change.
- 02/03:20 ms clock-preflight refusals, zero targets; no guard bypass.
- 04/06: later target-deadline failures, not a missing first state. Initial
  health log `states=0` was a startup snapshot, not final counters. Trace06
  proved real state/target exchange; do not classify as slow ADC or no feedback.
- 05: test candidate placed on `/run` (noexec) failed at EXEC before connection.
  Moved temporary test executable to a root-owned executable staging directory.
- 07: ACK-gated bench accepted7/applied6 before expiry; ingress remaining leases
  fell34.34→21.984 ms. No payload/torque/firmware fix justified by this.
- 08: independent producer passed, same physics/firmware/100 ms window.

Fresh native rebuild **before tracing** matched installed bridge SHA256
`5d70f8a118cbb3c3d87764bbc196b39636c109acaafd96bd3510e9f5ca90a8af` exactly.
Therefore the older install date was **not** evidence of stale code. Final
temporary candidate added opt-in USB tracing only (SHA256
`ae538c81e6d33cec133fc95b9cc09526a72fc5b58ac6993be6bce15e9180f263`).
No installed binary replacement; no firmware changes. New policy self-test11
checks and3 hardware-free integration scenarios cover steady/latest-only
echo→starvation, expired rejection and powered-rail refusal.9 focused CTests
passed after changes. Full repo verify not rerun; existing dirty tree preserved.

Cleanup: one-use tokens absent, all transient listeners gone, both motor bridge
services inactive, drive base unit absent, SWD GPIO24/25 restored to inputs,
temporary executable copies removed (native staging source/build and raw logs
retained for reproduction). Original installed binary unchanged; firewall/key
files unchanged. Clock tunnel cancelled. No commit/push.

**Deployment issue found:** installed `bridge.env` and diagnostics manifest
still use old board ID `E6617C93E344B32B`, not replacement `E66598541B622B33`.
The bench used the correct path explicitly, so success does not qualify that
service configuration. Next software batch: update the reviewed manifest/device
path without starting drive, then sustained rail-off/full-runtime and adversarial
Wi-Fi tests with fresh clock evidence. Powered startup/relay/loaded watchdog
and walking qualification remain separately supervised work.

[Machine-readable evidence and raw hashes](testing-baselines/hardware/async-main-hub-rail-off-report-2026-10-14-01.json).

### Reviewed replacement-board deployment update — 2026-10-14

The deployment finding above is resolved. Using the **installed** diagnostics
installer and installed binary/credential sources, the reviewed plan changed
only `/etc/hexapod-bridge/bridge.env` and
`/etc/hexapod-bridge/diagnostics-manifest.json`:
`E6617C93E344B32B` → `E66598541B622B33`. The new by-ID path exists
and resolves to `/dev/ttyACM0`.

Live apply and package verification passed, including credential permissions,
trust checks and systemd unit validation. The subsequent plan reported zero
changes. The installed bridge binary, keys/certificates, firewall allowlist and
main-hub guard/drop-ins were not changed. The diagnostics unit remains static
and inactive; the drive base unit remains absent/inactive. Port 9872 has no
listener. No USB, relay, target or enable command was sent in this batch.

Rollback data is retained on the Pi at
`/var/lib/hexapod-bridge/backup-1791971394520040265`; use the installed
diagnostics installer's rollback operation while the service is inactive.
The longer rail-off test was **skipped at the owner's request**, not passed.
The offline deployment-package regression passed (1/1, 11.75 seconds).
Powered driving and sustained/adversarial Wi-Fi qualification remain open.
No commit/push.

[Deployment evidence](testing-baselines/hardware/servo2040-deployment-device-update-report-2026-10-14-01.json).
