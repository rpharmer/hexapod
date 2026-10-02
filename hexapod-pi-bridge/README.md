# Raspberry Pi 5 robot bridge

This is the selected on-robot Wi-Fi/USB bridge, with the control server still
off-robot. It is a standalone Linux C++17 service; it does not run gait,
invent Pico acknowledgements/heartbeats, replay targets, or auto-arm motors.
The FNK0104N ESP implementation is retained as an alternative.

Status (2026-10-02): Pi-native tests and a physical, diagnostics-only
mutual-TLS Wi-Fi → Pi → Servo 2040 read path pass with the servo rail
disconnected. Power isolation, the 2 ms control cadence and powered operation
are **not** qualified. Opt-in async modes passed Pi-native pseudo-USB tests;
100 Pi-local and 120 cross-host rail-disconnected unchanged-angle async targets
also passed against the actual Pico, followed by the expected latched watchdog
rejection. Sustained loaded/interfered Wi-Fi and a powered safe state remain
untested.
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
client certificate. The Pi certificate needs its actual numeric IPv4 address
as an IP subjectAltName and serverAuth usage; the Linux client certificate
needs clientAuth usage. Use a fixed/reserved robot address or reissue the
certificate when the address changes. Keep CA private keys off the robot.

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

Optional flags: `--listen <IPv4>` (default `0.0.0.0`), `--port <1..65535>`
(default `9872`), `--allow-actuation` (default **off**), and `--help`.
Restrict the port to the control server with the robot firewall and use a
trusted network; no public port forwarding. USB CDC uses raw termios at
115200 (USB CDC baud is not the UART's electrical baud).

From `hexapod-server/` on the off-robot server, use `Runtime.Mode="serial"`:

```bash
./build/hexapod-server --config config.txt \
  --hardware-link wifi --hardware-host 192.0.2.20 --hardware-port 9872 \
  --hardware-ca-file /secure/pi-ca.pem \
  --hardware-client-cert /secure/linux-client.pem \
  --hardware-client-key /secure/linux-client-key.pem
```

Replace documentation address `192.0.2.20` with the Pi's actual address.
For future qualified powered trials, use the disabled-at-boot client firmware,
explicitly enable bridge `--allow-actuation`, and separately request the
server's `--arm-servos-after-first-target`. The bridge flag only permits
commands: it does not enable servos. The legacy USB client can enable output
at boot; this service cannot make that legacy firmware safe.

## Read-only link probe

On a servo-off bench, with the bridge running **without** `--allow-actuation`,
the off-robot host can check TLS, the Pico handshake, all 18 output-disable
bits, state validity and read RTT without launching the control server:

```bash
python3 hexapod-pi-bridge/tools/probe_bridge_readonly.py \
  --host 192.0.2.20 --port 9872 \
  --ca /secure/pi-ca.pem \
  --cert /secure/linux-client.pem --key /secure/linux-client-key.pem \
  --samples 100 --period-ms 50
```

The tool sends only `HELLO`, `GET_SERVOS_ENABLED` and
`GET_FULL_HARDWARE_STATE`; it fails if an output is enabled or the reported
rail voltage exceeds 0.5 V. It checks the Pi certificate's numeric IP SAN
and emits JSON with RTT p50/p95/p99/max. This is a **diagnostic read RTT**, not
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
all outputs disabled and rail voltage below 0.5 V. The separate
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

## Supervised deployment

After testing on the Pi, install the binary with CMake's install step, create
a dedicated `hexapod` service account with USB access, and manually deploy the
templates in `deploy/` to `/etc/systemd/system/hexapod-pi-bridge.service` and
`/etc/hexapod-bridge/bridge.env`. Replace every placeholder, provision PEM files
separately, and keep `ACTUATION_OPTION` empty. Nothing in the build installs,
starts, flashes, or enables this service automatically.

The sample unit permits ttyACM devices only. Adjust that allowlist deliberately
if the actual device enumerates differently. Use a stable by-id path; do not
blindly select whichever serial device appears first. Logs go to the journal
with authentication result, epoch, close reason and request/reply/timeout
counters, never credential contents. The process exits on USB loss; systemd
retries after 3 seconds. Every startup and session disconnect imposes a
2.2-second Pico-owner release quarantine. Missing credentials, a busy device,
bad clock/certificates or USB failure fail closed.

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
estimate. LiDAR acquisition and **control** estimator sensor ingress remain unimplemented.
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
Rate/mode encoders, offline previews and recorded-request replay are implemented;
the live setter transport is not implemented and neither command has a
documented acknowledgement. I2C register `0x61` offers mode readback only over a separately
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

The existing replay analyzer also understands deliberately recorded
`report-rate-configuration` and `algorithm-configuration` JSONL captures.
The schema-1 header must include `command_hex` plus exactly one matching field:
`requested_report_rate_hz` or `requested_algorithm`. Replay requires exactly
one `tx` record with the same encoded command and an integer timestamp within
the capture. Missing/duplicate transmission, invalid values, altered bytes,
mixed requests, clear/reset and undocumented commands are rejected. There is
no live writer for these capture modes yet; tests use synthetic offline records.

Configuration evidence always reports `requested_unconfirmed`, not a verified
device setting. A firmware reply or an invented status frame cannot confirm
these no-ack setters. Rate replay reports per-channel post-transmit receipt
counts, grouping, gaps and interval-rate estimates, without a pass threshold.
Matching observed cadence is not readback or proof of persistence; buffered
samples acquired before the command can arrive later. One receipt group has
no usable rate estimate. USB receipt time is not internal sample/acquisition
time, and mode is never inferred from motion or unrelated replies.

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
