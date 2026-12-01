# hexapod-client

Firmware for the **Pimoroni Servo 2040**. It drives 18 servos, reads analog/sensor channels, controls a relay pin, and exchanges framed packets with `hexapod-server` over USB serial.

Both USB-only and optional dual-port firmware now leave all servo outputs
disabled at boot. The host must send a complete joint target and explicitly
enable outputs; a plain USB connection or HELLO is never an arm command. For
the synchronous server, the opt-in `--arm-servos-after-first-target` path
provides that sequence. The async Wi-Fi driving path is still under
development and must not be used to power the robot yet.

Dual USB/UART framing and single-owner arbitration are implemented in a
**bench-only opt-in build**. The selected Pi bridge uses USB CDC; its Wi-Fi
side is a separate, opt-in async path, not the Servo 2040 UART build. The
server also has an opt-in arm-after-first-target sequence, but physical
loss-of-link behavior
and the UART cable have not been qualified. See
[the hardware-link architecture](../docs/HARDWARE_LINK_ARCHITECTURE.md)
and [delivery campaign](../docs/HARDWARE_WIFI_BRIDGE_CAMPAIGN.md) before
wiring or changing the boot/ownership behavior.

## Responsibilities

- Initialize Servo 2040 peripherals and an 18-channel servo cluster.
- Apply per-servo pulse calibration values from host configuration.
- Wait for host serial availability and enforce handshake/lifecycle state.
- Dispatch motion, sensing, and power commands from `hexapod-common` protocol IDs.
- Return full hardware snapshots for host estimation and diagnostics.

## Source map

- `firmware_boot.cpp` — hardware bring-up/teardown and handshake helpers.
- `command_dispatch.cpp` — runtime command loop and domain dispatch.
- `motion_commands.cpp` — calibration and joint target handlers.
- `sensing_commands.cpp` — sensors, current, voltage, full-state handlers.
- `power_commands.cpp` — relay and servo-enable handlers.
- `firmware_context.cpp/.hpp` — shared firmware runtime state.
- `serialCommsClient.cpp/.hpp` — USB CDC transport and opt-in Qw/ST UART1 transport.
- `client_link.hpp` — independent USB/UART framing and ownership state.
- `../hexapod-common/`* — framed protocol implementation and command IDs.

## Runtime lifecycle

Firmware state transitions:

- `BOOT`
- `WAITING_FOR_HOST`
- `ACTIVE`
- `STOPPING`
- `OFF`

## Repository assumptions

Default sibling layout:

```text
<workspace>/
├── pico-sdk/
├── pimoroni-pico/
└── hexapod/
    └── hexapod-client/
```

`pico_sdk_import.cmake` and `pimoroni_pico_import.cmake` rely on this layout unless overridden.

## Prerequisites

```bash
sudo apt update
sudo apt install -y cmake gcc-arm-none-eabi build-essential
```

If missing, clone dependencies:

```bash
git clone https://github.com/raspberrypi/pico-sdk
git -C pico-sdk submodule update --init

git clone https://github.com/pimoroni/pimoroni-pico
```

Recommended environment variable:

```bash
export PICO_SDK_PATH="/absolute/path/to/pico-sdk"
```

## Build

From `hexapod-client/`:

### 1) Optional dependency setup target

```bash
cmake -S . -B build -DHEXAPOD_CLIENT_SETUP_SDKS_ONLY=ON
cmake --build build --target setup-sdks
```

### 2) Full firmware target

```bash
cmake -S . -B build -DHEXAPOD_CLIENT_SETUP_SDKS_ONLY=OFF
cmake --build build --target hexapod-client
```

Typical artifacts under `build/`:

- `hexapod-client.elf`
- `hexapod-client.uf2`
- `hexapod-client.hex`

For a **servo-power-off bench build only**, from `hexapod-client/`:

```bash
cmake -S . -B build-aux-uart -DHEXAPOD_CLIENT_ENABLE_AUX_UART=ON
cmake --build build-aux-uart --target hexapod-client
```

This enables Servo 2040 GPIO20/21 as UART1 on the Qw/ST connector (I2C is no
longer available there), starts without waiting for USB, and leaves every
servo disabled until an explicit owner command enables it. The 1 Mbaud value
is only a bench candidate. Do not flash this build onto a powered walking
robot or assume the cable/power arrangement is qualified.

## Host tests (native)

Run host-mode command/router tests without Pico SDK or toolchain:

```bash
cd hexapod-client
cmake --preset host-tests
cmake --build --preset host-tests -j
ctest --preset host-tests --output-on-failure
```

Equivalent non-preset commands:

```bash
cd hexapod-client
cmake -S . -B build-host-tests -DHEXAPOD_CLIENT_ENABLE_HOST_TESTS=ON
cmake --build build-host-tests -j
ctest --test-dir build-host-tests --output-on-failure
```

Clean rebuild when switching SDK locations or CMake cache settings:

```bash
cd hexapod-client
rm -rf build
cmake -S . -B build -DHEXAPOD_CLIENT_SETUP_SDKS_ONLY=OFF
cmake --build build --target hexapod-client
```

## Flashing

### UF2 drag-and-drop

1. Hold BOOTSEL while connecting the board.
2. Wait for the USB mass-storage device.
3. Copy `build/hexapod-client.uf2` to the device.

### OpenOCD helper target

```bash
cmake --build build --target program-pico
```

This uses the generated script `build/program-pico.sh`. Its Pi GPIO adapter
configuration is the project-owned
[`openocd/linuxgpiod-new.cfg`](openocd/linuxgpiod-new.cfg); the OpenOCD
executable and standard RP2040 target script must still be installed separately.
The tracked GPIO commands match the project's Pi-installed RP2040 OpenOCD fork
(`0.11.0-g8e3c38f`). The newer `adapter gpio ... -chip` syntax does not work
with that fork. On 2026-09-30, a rail-disconnected Servo 2040 was detected,
backed up, programmed and verified over these Pi GPIO pins; this is a bench
flash result, not a powered-robot approval.

The Pi's OpenOCD source checkout was copied to this development host at
`~/pico/openocd/` on 2026-09-30. It is a **separate Git repository**, not a
submodule of `hexapod`: Raspberry Pi's `rp2040` OpenOCD at `8e3c38f`, plus
local commit `e78601f` preserving the original Pi 5 GPIO file. That commit
has not been pushed to an OpenOCD fork; the equivalent configuration above is
tracked and published with `hexapod` instead. Copied ARM build products and
JimTcl generated files must be rebuilt for another host. No flashing was
performed during this copy or the IMU-only Pi bench.

## Protocol highlights

Defined in `../hexapod-common/include/hexapod-common.hpp` and described in `../docs/FIRMWARE.md`.

Common commands:

- `HELLO`, `HEARTBEAT`, `KILL`
- `SET_ANGLE_CALIBRATIONS`, `SET_TARGET_ANGLE`, `SET_JOINT_TARGETS`
- `SET_BENCH_SERVO_TARGET` (isolated, watchdog-backed bench session only)
- `SET_BENCH_SERVO_PAIR_TARGET` (separately negotiated two-output bench session only)
- `SET_BENCH_NEUTRAL_STAGE` (separately negotiated zero-only sequential supported centring)
- `SET_POWER_RELAY`, `SET_SERVOS_ENABLED`, `GET_SERVOS_ENABLED`, `SET_SERVOS_TO_MID`
- `GET_ANGLE_CALIBRATIONS`, `GET_CURRENT`, `GET_VOLTAGE`, `GET_SENSOR`, `GET_FULL_HARDWARE_STATE`

An opt-in `HELLO` capability bit (`TARGET_WATCHDOG`, bit 1) is host-tested and
required by the Pi bridge's `--async-drive` path. Negotiating it disables all
servo outputs and the relay until a valid complete `SET_JOINT_TARGETS` arrives.
Only that command refreshes a separate 250 ms Pico-local timer in normal
watchdog sessions; state reads, heartbeats, malformed targets and legacy
single-angle commands cannot refresh it. Pimoroni's servo `value()` enables
PWM, so watchdog-backed all-joint target uploads now defer the hardware load
and preserve the prior output-enable mask. The host must explicitly arm it.
Expiry disables outputs, deasserts the relay, releases ownership and latches
a fault until firmware reset. Existing links that do not request the bit keep
their prior behavior. This torque-off response is a software candidate, **not
yet qualified as safe for a standing physical robot**. Rail-disconnected
Pi/Servo 2040 tests passed, but they do not authorize connecting motor power.

The opt-in `BENCH_SINGLE_SERVO` HELLO bit (bit 3) requires `TARGET_WATCHDOG`.
It starts with every output disabled and relay control low, locks the first
`SET_BENCH_SERVO_TARGET` joint index for the session, and permits at most
0.05 rad travel from that first angle in ordinary bench sessions. Optional
HELLO bit 5 (`BENCH_VISIBLE_STEP`) permits a separately supervised ~7° test
within 0.125 rad of the initial target; the host caps its request at 7° and
must verify the capability ACK. Existing small-step limits and normal driving
are unchanged. Only that channel can become enabled;
all-joint targets, legacy single-angle targets, calibration changes, and
`SET_SERVOS_TO_MID` are rejected. Nonzero `SET_SERVOS_ENABLED` masks are
rejected. Valid bench targets refresh the same 250 ms fault-latching watchdog.
Optional HELLO bit 4 (`BENCH_POWERED_BASELINE`) additionally permits a short
rail-powered, all-PWM-off measurement after selecting a fresh bench target.
It requires bits 1 and 3, never grants another channel, and does not extend
the watchdog. The host must require bit 4 in the ACK before using it; old
firmware cannot run this test. Ordinary driving and bench sessions without
bit 4 are unchanged. See the Pi tool's `--powered-baseline-ms` option and
[power characterisation campaign](../docs/SERVO_POWER_CHARACTERISATION_CAMPAIGN.md).
This is built and host-tested. The replacement board was flashed and its
capability/read-only safe state initially verified with the servo rail physically
cut off on 2026-10-08. Supported single-joint L33/R33 centring and ~7° trials have since completed;
see the [power campaign](../docs/SERVO_POWER_CHARACTERISATION_CAMPAIGN.md).
They do not qualify loaded gait or multi-servo enabling.

The separately opt-in `BENCH_NEUTRAL_SEQUENCE` HELLO bit 7 requires watchdog
bit 1, and rejects all other bench flags and angular feedback. ACK `0x86`
is mandatory. `SET_BENCH_NEUTRAL_STAGE` (`0x1D`, exactly one stage byte)
starts at stage 0/PWM-off and can add only one output at a time after at
least 500 ms dwell. The fixed order is L3 then R3, L2 then R2, L1 then R1,
each tibia -> femur -> coxa. Targets are zero only; other drive/angle/calibration
commands cannot bypass it. Every stage checks the exact prior mask; missing
or extra outputs fault all-off. Relay-off/all-off latch shutdown against late
stage frames. The 250 ms watchdog and 60 s absolute session limit remain
firmware-local. Host-side current/voltage/stability checks and trace recording
are in `../hexapod-pi-bridge/tools/bench_neutral_stance_supported.py`.
This is a supported test, not an unsupported stance controller. User-confirmed
zero geometry, fixed support and an independent cutoff are required. The
2026-10-10 extension is built/software-tested, flashed and verified. Rail-off
capability/reset checks and one supported all-18 sequential-zero/1 s hold
pass; **loaded stance, simultaneous startup and gait remain unqualified**.
A full prior-flash backup was retained on the Pi.

The local-cue firmware update is also flashed/verified (2026-10-10).
Neutral-only `GET_BENCH_NEUTRAL_CUE_INFO` (`0x1E`, empty request, response
`1,6,1`) advertises the local shutdown-red override. Watchdog/liveness,
mask faults and relay/all-output stops force six red LEDs; late non-red
writes cannot overwrite a latched stop. LED/query packets never keep targets
alive. Normal LED commands and safe-boot output behaviour are unchanged.
Rail-off blue/green/amber/red rehearsal passed and was visible to the operator.
See the Pi bridge's local-console instructions; **chat-only transfer is
disabled**. This does not qualify a loaded stance or walking.

The separately opt-in `BENCH_SERVO_PAIR` HELLO bit 6 requires watchdog bit 1
and rejects bits 3 and 4. `SET_BENCH_SERVO_PAIR_TARGET` (`0x1C`, ten bytes:
`id:u8, rad:f32, id:u8, rad:f32`, ascending IDs) validates and stages both
targets before one PWM-cluster load. The first pair locks both IDs and each
joint's excursion origin; bounds match ordinary/visible single bench modes.
Other 16 outputs stay off. Nonzero enable masks and other drive/calibration
paths are blocked; unexpected outputs latch shutdown. Relay-on requires
exactly both selected outputs and a fresh complete pair. The unchanged
250 ms watchdog stops both outputs; reads cannot renew it. Firmware is built
and software-tested. The pair extension was flashed/verified on 2026-10-08
and one supported near-centred 500 ms R33+L33 hold plus a bounded ~7°
paired move/return completed. Broader joint/load conditions, worst-case initial
correction, all-channel enabling and loaded gait remain unqualified.
No protocol-version bump or normal-drive behavior change. See the campaign
for full trace, installed ELF hash and outputs-off final readback.
The Pico calibration endpoints are now ±0.7854 rad (±45°), matching the
server's radian wire targets; older flashed builds used raw ±45 values and
therefore have a materially different target-to-PWM scale. The corrected
firmware requires a fresh supported, one-joint physical qualification.

Payload shape expectations:

- Calibration upload: `18 * 2 * sizeof(float)` bytes.
- Joint target upload: `18 * sizeof(float)` bytes (radians).
- Full-state response:
  - 18 floats (joint positions, radians)
  - 6 foot-contact bytes
  - battery voltage (`float`)
  - current draw (`float`)

## Troubleshooting

- **Pico SDK not found**: verify `PICO_SDK_PATH` and CMake import paths.
- **Pimoroni libraries missing**: confirm `pimoroni-pico` sibling checkout.
- **No serial handshake**: verify USB data cable, host serial device path, and protocol version.
- **Unexpected servo motion**: validate calibration ordering/ranges and radian-based command inputs.
- **Board repeatedly re-enumerates USB**: check power budget (servo rail brownout) and isolate from high-load servo startup during bring-up.

## Related docs

- Root overview: `../README.md`
- Shared protocol constants: `../hexapod-common/include/hexapod-common.hpp`
- Wire protocol details: `../docs/FIRMWARE.md`
