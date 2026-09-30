# Off-robot server and Wi-Fi bridge campaign

Started: 2026-09-24. Updated: 2026-09-30. Status: **Pi 5 selected; Linux TLS/USB bridge host-tested; read-only IMU reader has an initial Pi USB capture; no physical bridge verification or powered-robot approval**.
Architecture and current-code audit: [HARDWARE_LINK_ARCHITECTURE.md](HARDWARE_LINK_ARCHITECTURE.md).
Base checkpoint: `49c5c80` on `main`. This campaign does not certify the
physical robot for walking.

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
- [ ] Native Pi OS build and actual Servo 2040 servo-off protocol bench.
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
- [ ] Measure USB vs Wi-Fi RTT/target age and bus misses before powered trials.
  The 100 ms ingress bound is not a measured applied-target-age guarantee.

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
| Bridge board | Pi 5 selected; Pi-native build and physical tests open. FNK0104N code retained. | Servo-off Pi/USB bench and power qualification. |
| Server Wi-Fi transport | Linux connects to Pi over mutual TLS; IP SAN and a 100 ms authenticated ingress-age limit. Direct USB stays default. | Physical RTT/jitter, reconnect, certificate rejection and stale-target tests. |
| Fail-safe | Current ACTIVE no-packet timeout is 2 s and cuts servo power/relay. This may cause a fall. | Supported-robot safe-state experiment and independent e-stop test. |
| Loop cadence | Current hardware config requests 2 ms. No evidence Wi-Fi request/response meets it. | Direct-vs-Wi-Fi p99/max latency and missed-bus census. |
| Automatic failover | **Disabled by design.** CLI chooses one server link; Pico ownership changes only after safe release and explicit re-arm. | Dual-port contention/reconnect tests. |

Related sources: [FIRMWARE.md](FIRMWARE.md),
[EXTENDING_IO_AND_HARDWARE.md](EXTENDING_IO_AND_HARDWARE.md),
Freenove [FNK0104 model list](https://docs.freenove.com/projects/fnk0104/en/latest/fnk0104/codes/MAIN/Freenove_ESP32S3_Display.html)
and [3.5-inch schematic](https://github.com/Freenove/Freenove_ESP32_S3_Display/blob/main/Schematic/3.5inch_ESP32-S3_Display_Schematic.pdf),
Pimoroni [Servo 2040 schematic](https://cdn.shopify.com/s/files/1/0174/1800/files/servo2040_schematic.pdf?v=1648817752),
`hexapod-client/firmware_boot.cpp`, `hexapod-client/command_dispatch.cpp`,
`hexapod-server/src/hardware/bridge_link_manager.cpp`.
