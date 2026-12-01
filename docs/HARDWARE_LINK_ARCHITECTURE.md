# Physical robot link architecture

Status: **Pi 5 TLS/USB bridge selected; rail-off Pi-local and cross-host async benches passed, diagnostics-only Pi service installed but inactive, powered qualification open**. Updated 2026-10-06. The current
production hardware path is still Linux USB serial directly to the Pimoroni
Servo 2040. Dual-port framing and ownership now have native tests, and an
opt-in Servo 2040 UART build exists; an opt-in server arming sequence,
loopback TCP test transport and authenticated Wi-Fi transport exist. A
standalone Linux bridge now runs the shared session policy over mutual TLS
and USB CDC. WSL tests exercise the actual daemon with a pseudo-USB device.
ESP-IDF firmware remains an alternative. Rail-disconnected bridge tests do
not qualify the robot's powered safety or power arrangement.
This document is not a wiring diagram or a claim of hardware readiness. Track delivery in
[HARDWARE_WIFI_BRIDGE_CAMPAIGN.md](HARDWARE_WIFI_BRIDGE_CAMPAIGN.md).

## Intended topology

```text
Direct development path:
  Linux server -- USB CDC cable ----------------------> Servo 2040 (RP2040)

Robot-mounted wireless path:
  Linux server -- Wi-Fi -- Raspberry Pi 5 -- USB CDC --> Servo 2040 (RP2040)
                               |
                        IMU / LiDAR (future)
```

The Linux server remains the control authority and operator console. The
Servo 2040 remains the 18-servo, sensing, relay and power-command client. The
Pi 5 is a bounded transport bridge and future sensor hub, not a second gait
controller. The server explicitly selects **one** hardware link at launch.
The Servo 2040 may listen on both USB CDC and UART, but accepts the first
*valid protocol handshake*, not merely the first electrical connection.

## Selected Pi 5 deployment

`hexapod-pi-bridge/` is a separate Linux service. The off-robot server's existing
`--hardware-link wifi` connects to it over mutual TLS; requests use the same
timestamped envelope and unchanged Pico frames as the ESP implementation.
USB CDC replaces UART wiring. `hexapod-common` owns shared session/framing
policy. Startup and reconnect quarantine prevent inheriting a previous Pico
owner; USB loss exits the service, and no cached targets/heartbeats are replayed.
The service defaults to diagnostics-only, with explicit actuator permission
and server/client arming requirements. See [its runbook](../hexapod-pi-bridge/README.md).
Opt-in async-v1 read-only and driving paths are host-tested. The driving
server adapter has a separate TLS worker, fresh-sample identity, target lease
and Pico-applied ACK; a Pi one-use re-arm file and Pico watchdog/safe-boot
grant are mandatory. The synchronous `wifi` path and read-only observer stay
separate. One hundred Pi-local and 120 cross-host rail-disconnected,
unchanged-angle Pi/Pico async targets passed; **no powered robot or sustained
loaded/interfered Wi-Fi driving path has been qualified.**

The Pi's USB power may supply Servo 2040 logic only after the board's
logic/servo-power separation and backfeed paths are verified. Keep motor power
separately rated/protected. Plan a Pi-compatible regulated supply including
all sensor loads; [Pi power guidance](https://www.raspberrypi.com/documentation/computers/getting-started.html)
is not approval of a specific battery/regulator wiring scheme.

The separate [Linux/Pi IMU reader](../hexapod-pi-bridge/README.md#continuous-linuxpi-imu-reader)
now provides local read-only acquisition with host receipt times, validity/age,
reconnect epochs and bounded output. It is host-tested, not Pi/USB-qualified.
A [separate authenticated observe-only ingress/display](IMU_OBSERVATION_PROTOCOL.md)
now runs beside the server; it is not a `RobotRuntime` sensor/estimator input.
LiDAR acquisition and estimator sensor ingress remain unimplemented.
IMU/LiDAR still need clock mapping, coordinate-frame and extrinsic calibration,
bounded independent channels and unplug/recovery tests. Never block actuator
RPCs behind scans or synthesize sensor data inside Pico acknowledgements.

## ESP alternative (historical wiring, not selected)

UART is the ESP32-S3-to-Servo 2040 prototype link. This retains USB
CDC for direct development and avoids requiring the ESP32-S3 board to power and
host a USB device. **The user has confirmed FNK0104N as the ESP32-S3 board.**
The physical board revision, cable/connector orientation, power distribution
and qualified baud rate still need bench verification. RP2040 and ESP32-S3 both
provide hardware UARTs, but electrical wiring must be checked before connecting them:
[Raspberry Pi Pico SDK UART](https://www.raspberrypi.com/documentation/pico-sdk/hardware.html),
[ESP-IDF ESP32-S3 UART](https://docs.espressif.com/projects/esp-idf/en/v5.4.1/esp32s3/api-reference/peripherals/uart.html).

### Confirmed model: Freenove FNK0104N

Freenove identifies FNK0104N as its **3.5-inch, 320 x 480 ESP32-S3 display
board with touch**, rather than a bare development module. Its published
[3.5-inch schematic](https://github.com/Freenove/Freenove_ESP32_S3_Display/blob/main/Schematic/3.5inch_ESP32-S3_Display_Schematic.pdf)
shows an external UART connector `P2`: pin 4 `RXD0` (ESP GPIO44), pin 3
`TXD0` (GPIO43), pin 2 ground and pin 1 a switched `+5` net. It also shows
an extended-I/O connector with GPIO45/46, but those are ESP32-S3 strapping
pins and are not the first-choice robot link. The display, touch, SD, audio
and other onboard circuits already consume many pins. See Freenove's
[model list](https://docs.freenove.com/projects/fnk0104/en/latest/fnk0104/codes/MAIN/Freenove_ESP32S3_Display.html)
and Espressif's [UART/strapping guidance](https://docs.espressif.com/projects/esp-hardware-design-guidelines/en/latest/esp32s3/schematic-checklist.html).

The Servo 2040's published [schematic](https://cdn.shopify.com/s/files/1/0174/1800/files/servo2040_schematic.pdf?v=1648817752)
and `servo2040.hpp` place GPIO20/21 on its Qw/ST I2C connector. The
[RP2040 pin-function table](https://www.raspberrypi.com/documentation/pico-sdk/hardware.html)
also maps GPIO20 to UART1 TX and GPIO21 to UART1 RX. This firmware does not
currently use the Qw/ST I2C bus, so the opt-in build re-muxes those two pins
to UART1. That build **cannot simultaneously use Qw/ST as I2C**. The intended
signal pairing is Servo 2040 GPIO20 TX to FNK0104N `P2` RXD0, GPIO21 RX from
`P2` TXD0, plus common ground; neither connector's power pin is part of that
signal pairing.

This pairing is **not an approved wiring instruction**. `P2` pin 1 carries a
`+5` net and must not be connected to Servo 2040 logic or a servo rail. First
confirm both physical connector orientations/revisions, measure signal levels
and power behavior, then select the cable and independent supply strategy.
The exposed `RXD0`/`TXD0` are UART0, which may carry ESP boot/download or
console output; keep that traffic separate from robot protocol frames, and
test boot/reset with the client connected. Freenove's
[serial guide](https://docs.freenove.com/projects/fnk0104/en/latest/fnk0104/codes/MAIN/1_Serial.html)
also distinguishes the onboard USB serial interface from the external UART.

## Current code, and the seam to change

| Layer | Current implementation | Intended extension |
|---|---|---|
| Wire protocol | `hexapod-common` frames `STX/LEN/SEQ/CMD/PAYLOAD/CRC16/ETX`; `HELLO`, ACK/NACK, heartbeat, joint targets and state reads are shared. | Preserve the framed protocol and version check end to end. A Wi-Fi socket is a transport, not a new command namespace. |
| Servo 2040 | Both USB-only and opt-in UART builds now keep servos disabled at boot. The UART build polls independent USB/UART frame buffers and gives the first valid `HELLO` exclusive ownership. An acknowledged complete target and explicit enable are needed before output. | Qualify the UART cable and baud rate, and test host arming and loss-of-link behavior with motors isolated. |
| Server | `Runtime.Mode = "serial"` constructs `SimpleHardwareBridge`; `BridgeLinkManager` creates `SerialCommsServer` unless an `IPacketEndpoint` is injected. `--arm-servos-after-first-target` is opt-in. `tcp-loopback` is local-only; `wifi` uses mutual TLS, CA and DNS/IP SAN validation. A new `HELLO` invalidates arming and requires explicit re-arm. | Qualify RTT, failures and command-age behavior on the actual robot. |
| Pi 5 (selected) | `hexapod-pi-bridge/` serves mutual TLS to exclusive USB CDC, with shared age/framing/owner policy, startup quarantine and diagnostics-only default. Pi-native build and rail-off USB/Wi-Fi benches passed. Robot-specific credentials and a diagnostics-only unit are installed (`static`/inactive); the narrow allowlist firewall is active. | Move CA private keys offline; recheck DNS, DHCP allowlist and clock after sleep/restart and before use; qualify loaded Wi-Fi, powered safety and physical faults. No actuation-capable service is installed. |
| ESP32-S3 (alternative) | ESP-IDF mutual-TLS listener, encrypted-NVS provisioning, reconnect quarantine and age gate. Shared policy matches Pi; default listener off. | Optional only; ESP secure provisioning and UART qualification are not Pi deployment requirements. |

The operator interface has `--hardware-link usb` (default),
`--hardware-link tcp-loopback --hardware-port N` (bench only), or
`--hardware-link wifi` with an IPv4 host, port, CA and Linux client
certificate/key. The server verifies the robot bridge certificate's selected
DNS or IP SAN;
the bridge verifies the Linux client certificate against its provisioned CA.
The separate `--arm-servos-after-first-target` flag is available for bench use
with disabled-at-boot firmware only. Keep `Runtime.Mode = "serial"`
for actual hardware and do not reuse simulator mode selection to mean network
transport. The Linux server initiates connections to the Pi listener (or the
ESP alternative if deliberately selected).
An ordered byte stream is a reasonable first prototype for the existing
request/response protocol, but bounded application deadlines matter even if
TCP guarantees ordered delivery: an old target delivered late is still wrong.

## Authority and reconnection contract

The Servo 2040 has exactly one active owner, identified by **interface and
session**. Proposed states are `Unpaired`, `ActiveUsb`, `ActiveUart`, and
`LinkLostSafe`; the implementation may name them differently. The required
behavior is:

1. Boot with motor output in a documented safe state. Both ports may receive
   bytes, but neither controls motion before a valid versioned `HELLO`.
2. The first valid `HELLO` obtains exclusive ownership. A second endpoint gets
   an explicit busy/rejected response; it cannot send a joint target, power
   command or heartbeat that affects the active session.
3. Only **fresh, decoded frames from the owner** renew liveness. Invalid CRC,
   partial frames, traffic from the inactive port and local bridge activity do
   not. The bridge must not synthesize a host heartbeat during Wi-Fi loss.
4. On disconnect, timeout, client reset or server restart, stop accepting old
   targets, flush both bridge directions and enter the defined safe state.
   Reconnection starts with a fresh `HELLO` and explicit re-arm; no implicit
   mid-stride takeover or replay of queued packets.
5. A physical emergency stop must act independently of the server, Wi-Fi and
   robot bridge. It is not the visualiser's ordinary “Stand & hold” command.

The **opt-in firmware and host arming path only partially implement this
contract**. Both USB-only and dual-port builds now boot with servo outputs
disabled; the new firmware advertises this separately from its watchdog.
The dual-port firmware refreshes owner liveness only on valid owner commands.
Its two-second no-packet timeout disables all servos and deasserts the relay.
An additional host-tested `TARGET_WATCHDOG` HELLO capability is opt-in and
required by the Pi's `--async-drive` path: it starts with outputs disabled,
refreshes only on a complete joint target, and faults after 250 ms without
one, independent of owner reads or heartbeats. It latches until firmware
reset. This is a candidate firmware fail-closed behavior, not powered-robot
qualification.
On a standing robot, removing servo torque may cause a fall.
Safe-state behavior and the shorter physical link-loss deadline must be
chosen and tested with the actual power/relay/servo mechanics before a floor
trial. This document does not equate “torque off” with “safe in every pose.”

## Timing, freshness and network boundaries

The current hardware config requests a 2 ms bus period and has a 100 ms
serial timeout (`hexapod-server/config.txt`); the host link manager defaults
to a 500 ms link timeout and a 150 ms idle-heartbeat interval. These values
were chosen for the current path, **not qualified for Wi-Fi**. Measure the
complete request/ACK/state-response round trip, tail latency, jitter,
packet loss, reconnect time and age of applied joint targets under an actual
Wi-Fi link before deciding whether the off-robot control loop can keep its
present cadence. If it cannot, redesign the timing/protocol explicitly;
do not hide delay by silently increasing safety timeouts.

The Wi-Fi boundary must reject unauthorized operators and protect the robot
from untrusted packets. Select authentication and transport protection during
Phase 0; WPA access alone is not necessarily endpoint identity. Bound socket
and UART queues, close stale sessions on disconnect, and publish link state
to the server/visualiser. ESP-IDF requires applications to handle Wi-Fi
reconnection and socket state explicitly:
[ESP-IDF station scenarios](https://docs.espressif.com/projects/esp-idf/en/latest/esp32s3/api-guides/wifi-driver/station-scenarios.html).

## Open decisions before powered hardware trials

- Qualify Pi logic supply, USB cable/enumeration/by-id path, total downstream
  USB sensor/logic load, Servo 2040 power separation and backfeeding. No
  servo-rail current flows through the Pi USB power budget.
- Maintain the Pi's verified `raspberrypi.ultrahub` DNS resolution and the
  firewall allowlist for the control host's current DHCP address. Robot-specific
  mutual-TLS leaf credentials and the diagnostics-only firewall are installed;
  move CA private keys offline and remeasure the cross-host clock bound before
  every trial, including after sleep/restart. The server initiates the
  connection; automatic address discovery is not implemented.
- Measure USB and Wi-Fi round-trip latency and target age with the selected
  firmware before accepting an actuator cadence.
- ESP alternative only: confirm connector revisions, 3.3 V levels and UART
  timing; GPIO20/21 UART1 consumes Qw/ST I2C. Do not connect the FNK0104N
  `P2` power pin to Servo 2040 logic.
- Client safe pose/relay/torque behavior for loss of control, plus independent
  emergency-stop hardware and operator re-arm procedure.
- Measured bus cadence and age-of-command limits for a physical robot; do not
  assume the simulator's 5 ms harness period or the current 2 ms hardware
  setting automatically applies to Wi-Fi.

For the existing packet schema see [FIRMWARE.md](FIRMWARE.md). This feature
must not change the physics-sim solver, gait gates or visualiser command
authority merely to accommodate the new transport.
