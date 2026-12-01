# Hexapod Serial Protocol

This document defines the wire protocol used between `hexapod-server` (host) and `hexapod-client` (firmware).

The current physical transport is direct USB CDC. A separate deployment is
planned to carry these same frames from an off-robot server over Wi-Fi to an
FNK0104N ESP32-S3 and then UART to the Servo 2040. Dual-port firmware is
available only as an opt-in bench build; server/ESP transport and physical
safety qualification remain open. See
[HARDWARE_LINK_ARCHITECTURE.md](HARDWARE_LINK_ARCHITECTURE.md) and
[HARDWARE_WIFI_BRIDGE_CAMPAIGN.md](HARDWARE_WIFI_BRIDGE_CAMPAIGN.md).

## Transport framing

All messages use a framed packet format:

```text
[STX=0x7E][LEN][SEQ_LO][SEQ_HI][CMD][PAYLOAD...][CRC16_LO][CRC16_HI][ETX=0x7F]
```

- `LEN`: byte count of `SEQ_LO + SEQ_HI + CMD + PAYLOAD`.
- `SEQ`: request/response sequence number (`uint16`, little-endian as `SEQ_LO` then `SEQ_HI`) used to correlate replies with requests.
- `CRC16`: CRC-CCITT over `LEN + SEQ_LO + SEQ_HI + CMD + PAYLOAD`.
- `STX/ETX`: start/end delimiters.

Reference implementation:

- `hexapod-common/include/framing.hpp`
- `hexapod-common/framing.cpp`

Decoder behavior on both host and firmware:

1. Append incoming bytes to a rolling RX buffer.
2. Repeatedly call `tryDecodePacket(rxBuffer, packet)`.
3. On parse errors (`LEN`, `CRC`, or `ETX` invalid), decoder drops bytes and re-syncs to the next `STX`.

## Common constants

- Protocol version: `0x04`
- ACK/NACK:
  - `ACK  = 0x11`
  - `NACK = 0x12`
- Status:
  - `STATUS_OK = 0x00`
  - `STATUS_BUSY = 0x01`
- Errors:
  - `TIMEOUT = 0xA1`
  - `VERSION_MISMATCH = 0xA2`
  - `INVALID_ARGUMENT = 0xA3`
  - `INVALID_PAYLOAD_LENGTH = 0xA4`
  - `OUT_OF_RANGE_INDEX = 0xA5`
  - `UNSUPPORTED_COMMAND = 0xA6`
  - `BUSY_NOT_READY = 0xA7`

## Command table


| Command                   | Value  | Direction       | Request payload                                            | Response                                                                                                  |
| ------------------------- | ------ | --------------- | ---------------------------------------------------------- | --------------------------------------------------------------------------------------------------------- |
| *Sequence handling*       | -      | Bidirectional   | Every request includes a 2-byte `SEQ` in the frame header. | Every response echoes the same `SEQ` value from the request.                                              |
| `HELLO`                   | `0x10` | Server → Client | `version:u8, capabilities:u8`                              | `ACK(version:u8,status:u8,device_id:u8,capabilities:u8)` or `NACK(error:u8)`                               |
| `SET_ANGLE_CALIBRATIONS`  | `0x01` | Server → Client | 18 × `(min:f32, max:f32)`                                  | `ACK` or `NACK(error:u8)`                                                                                 |
| `SET_TARGET_ANGLE`        | `0x02` | Server → Client | `servo_id:u8, angle:f32`                                   | `ACK` or `NACK(error:u8)`                                                                                 |
| `SET_POWER_RELAY`         | `0x03` | Server → Client | `relay_state:u8` (`0`/`1`)                                 | `ACK` or `NACK(error:u8)`                                                                                 |
| `GET_ANGLE_CALIBRATIONS`  | `0x04` | Server → Client | *none*                                                     | `ACK` + 18 × `(min:f32, max:f32)` or `NACK(error:u8)`                                                     |
| `GET_CURRENT`             | `0x05` | Server → Client | *none*                                                     | `ACK(current:f32)` or `NACK(error:u8)`                                                                    |
| `GET_VOLTAGE`             | `0x06` | Server → Client | *none*                                                     | `ACK(voltage:f32)` or `NACK(error:u8)`                                                                    |
| `GET_SENSOR`              | `0x07` | Server → Client | `sensor_id:u8`                                             | `ACK(voltage:f32)` or `NACK(error:u8)`                                                                    |
| `SET_JOINT_TARGETS`       | `0x13` | Server → Client | 18 × `target_pos_rad:f32`                                  | `ACK` or `NACK(error:u8)`                                                                                 |
| `GET_FULL_HARDWARE_STATE` | `0x14` | Server → Client | *none*                                                     | `ACK` + 18 × `joint_pos_rad:f32`, 6 × `foot_contact:u8`, `voltage:f32`, `current:f32` or `NACK(error:u8)` |
| `SET_SERVOS_ENABLED`      | `0x15` | Server → Client | 18 × `enable:bool`                                         | `ACK` or `NACK(error:u8)`                                                                                 |
| `GET_SERVOS_ENABLED`      | `0x16` | Server → Client | *none*                                                     | `ACK` + 18 × `enable:bool` or `NACK(error:u8)`                                                            |
| `SET_SERVOS_TO_MID`       | `0x17` | Server → Client | *none*                                                     | `ACK` or `NACK(error:u8)`                                                                                 |
| `SET_BENCH_SERVO_TARGET`  | `0x1B` | Bench → Client  | `servo_id:u8, angle_rad:f32`                                | `ACK` or `NACK(error:u8)`                                                                                 |
| `SET_BENCH_SERVO_PAIR_TARGET` | `0x1C` | Bench → Client | `first_id:u8, first_rad:f32, second_id:u8, second_rad:f32` | `ACK` or `NACK(error:u8)` |
| `SET_BENCH_NEUTRAL_STAGE` | `0x1D` | Bench → Client | `stage:u8` (0..18; fixed zero-only prefix) | `ACK` or `NACK(error:u8)` |
| `GET_BENCH_NEUTRAL_CUE_INFO` | `0x1E` | Bench → Client | empty | `ACK(version:u8=1, led_count:u8=6, shutdown_red_override:u8=1)` in neutral mode; otherwise `NACK` |


> Multibyte numeric fields are serialized in little-endian byte order.

`BENCH_POWERED_BASELINE` is optional HELLO capability bit 4. It requires
`BENCH_SINGLE_SERVO` and `TARGET_WATCHDOG`; unsupported firmware does not grant
the bit, so the host must stop before targets/relay changes. It permits relay
close with all PWM disabled only after a fresh selected bench target has
established the unchanged 250 ms watchdog. It does not arm an output, permit
another servo, or let reads/heartbeats renew the target. Normal bench sessions
without bit 4 still require exactly the selected output before relay close.
The diagnostic host limits the powered/PWM-off plateau to 50..100 ms and
stops before enabling if its 200 ms pre-enable margin is exceeded. Closing
the relay supplies the shared servo power rail; enabling PWM is separate.

`BENCH_VISIBLE_STEP` is optional HELLO capability bit 5, requiring isolated
bench bit 3 **or paired bench bit 6**, plus watchdog bit 1. It permits up to 0.125 rad excursion from the
first selected target (~7°, with float margin); absolute ±0.7854 rad bounds,
one-joint locking and the 250 ms fault-latching watchdog remain active. The
host's explicit `--visible-step` path caps the requested delta at 7° and
requires this bit in the ACK before targets/relay changes. Old firmware is
rejected, not bypassed. Without bit 5 the firmware's 0.05 rad bench excursion
limit remains unchanged. The visible-step extension itself changes no command
payload or protocol version; paired mode adds the separate command below.

`BENCH_NEUTRAL_SEQUENCE` is optional HELLO capability bit 7. It requires
watchdog bit 1 and rejects angular-feedback, single/pair, powered-baseline
and visible-step flags. HELLO ACK is `0x86` including safe boot. Normal
protocol version/payloads remain unchanged; old firmware is rejected by the
bench tool, never bypassed. The complete 1-byte `SET_BENCH_NEUTRAL_STAGE`
payload contains no arbitrary angle: every newly enabled joint receives
**0 rad**. The operator must confirm that electrical zero is mechanically
safe; this is not an IK-generated standing pose.

Stage 0 primes the watchdog with all PWM disabled, permitting one common
relay close and a rail-on/PWM-off baseline. Stage N enables the fixed prefix:
L33,L32,L31,R33,R32,R31,L23,L22,L21,R23,R22,R21,L13,L12,L11,R13,R12,R11
(wire IDs 5,4,3,2,1,0,11,10,9,8,7,6,17,16,15,14,13,12).
Only repeats or an increment of one are accepted, with at least 500 ms
between increments including the first. Repeats refresh the 250 ms target
watchdog without loading PWM or silently re-enabling a missing joint.
Bad size, skipped/early/backward stage or out-of-range count does not refresh
freshness. An unexpected enable mask latches all-off/relay-off. Other
target/calibration/enable paths remain blocked. Relay-off or an all-zero
enable mask also latches neutral shutdown; delayed frames cannot re-arm.
The normal watchdog and an independent 60 s session deadline require reset
after expiry. This mode changes no normal-drive semantics and does not
provide an unbounded standing hold. Software is tested/built and flashed/
verified as of 2026-10-10. Rail-off capability/reset readbacks and one supported
18-joint sequential-zero/1 s hold pass. Loaded stance, simultaneous startup
and gait qualification remain pending.

The local-cue extension (2026-10-10) adds the read-only `0x1E` contract without
changing version 4 framing, existing payload sizes, normal LED presence/count
or capability bits. It is available only in watchdog-backed neutral mode.
LED writes and cue reads **never refresh target freshness**. Every neutral
watchdog/liveness, mask-fault and relay/all-output shutdown displays all six
LEDs red `(64,0,0)`; a latched fault rejects delayed non-red LED writes.
Only the identical red frame remains accepted during cleanup. Normal-drive
LED control is unchanged. Local-guided bench checks this contract before
priming stage 0 or closing the relay; older firmware is refused.

Flashing blue means keep supported, flashing green lower gently (10 s),
flashing amber raise/support now (up to 20 s), red stop. Host timing and LED
countdown run on the Pi, not via chat. Colours are instructions, **not measured
pose/load or proof of relay/torque state**; steady boot green is not a lower
cue. The 30 s maximum transfer window, 50 s host, 60 s firmware, 250 ms
watchdog and electrical checks remain unchanged. Firmware flashed/verified;
rail-off LED-only rehearsal and operator visibility screen passed. No new
powered transfer or gait qualification.

`BENCH_SERVO_PAIR` is optional HELLO capability bit 6. It requires watchdog
bit 1, rejects single-servo bit 3 and powered-baseline bit 4, and is never
granted unless requested. The first valid `SET_BENCH_SERVO_PAIR_TARGET`
locks two distinct IDs in ascending order. The payload is exactly 10 bytes,
little endian, with no native-struct padding. Both finite angles must be in
±0.7854 rad; later targets stay within 0.05 rad of each joint's own initial
angle, or 0.125 rad with explicit visible-step bit 5. Both targets are
validated before either is staged; one cluster load applies the pair. An
invalid member changes neither target nor the watchdog timestamp.

Exactly the selected pair must be enabled before relay close. An unexpected
third output or incomplete relay-on mask disables all outputs, opens the
relay and latches a fault. Nonzero enable masks, single-bench targets, ordinary
joint targets, calibration changes and all-to-mid are rejected. Zero enable
masks and relay-off remain available for shutdown. Only complete valid pair
targets refresh the existing 250 ms watchdog; reads/heartbeats do not.
Expiry disables outputs and relay, releases ownership and requires reset.
The pair tool requires the capability ACK before any target/relay change;
unsupported firmware is rejected, not bypassed. Protocol version 4 and all
existing command payloads remain unchanged; this is an opt-in bench extension,
not a production drive mode. One supported near-centred 500 ms R33+L33 hold
completed after flash/verify on 2026-10-08, followed by one supported ~7°
upward pair move/return. Broader joint/load conditions, worst-case simultaneous
initial correction and all-channel enabling remain unqualified.

`BENCH_SINGLE_SERVO` is HELLO capability bit 3 and requires bit 1
(`TARGET_WATCHDOG`). In this opt-in session the first accepted bench target
locks one servo index; ordinary targets must stay within 0.05 rad of its first
angle (except the explicitly negotiated visible-step allowance above).
Valid bench targets refresh the 250 ms watchdog. Other target and
output-enabling commands are rejected. Normal watchdog-backed
`SET_JOINT_TARGETS` uploads do not enable previously disabled PWM outputs;
the separate enable mask remains authoritative. Legacy zero-capability
sessions retain their existing behavior. The bench command is not a general
server control command. The replacement board was flashed and the bench
capability and all-disabled state were read back with the servo rail cut off
on 2026-10-08. Supported single-joint L33/R33 trials have since completed;
paired motion and loaded gait remain unqualified. Servo pulse calibration
endpoints correspond to ±45° in **radians** (±0.7854), matching the wire target
unit; older flashed firmware used raw ±45 values and needs new physical
movement qualification.

## Handshake sequence

1. Server sends framed `HELLO` request with payload `PROTOCOL_VERSION` and capability flags.
2. Client validates version compatibility and readiness.
3. Client responds with either:
  - `ACK` payload: `PROTOCOL_VERSION, STATUS_OK, DEVICE_ID`, or
  - `NACK` payload with an error code (for example `VERSION_MISMATCH`).
4. Server retries up to three times if handshake fails or times out.

## Implementation notes

- Host implementation uses `SerialCommsServer::send_packet` / `recv_packet`.
- Firmware implementation uses `SerialCommsClient::send_packet` / `recv_packet`.
- Both wrappers use `encodePacket` and `tryDecodePacket` from `hexapod-common`.

## Command ID typing rule (internal vs edge)

**Rule:** use `CommandCode` (typed enum) for all internal APIs and control flow. Raw `uint8_t` command IDs are allowed only at explicit wire/compatibility seams.
Short version: **typed internally, raw at the protocol edges**.

### Allowed raw-ID seams

- Packet framing and transport boundaries where bytes are serialized/deserialized:
  - `hexapod-common/include/framing.hpp` + `hexapod-common/framing.cpp`
  - `SerialComms::send_packet(...)` and `DecodedPacket::cmd`
  - `TransportSession::send(...)` and `wait_for_ack(...)`
- Protocol compatibility aliases in `hexapod-common/include/hexapod-common.hpp` (for gradual migration only).

### Internal typing requirements

- Convert raw decoded `packet.cmd` to `CommandCode` immediately via `try_parse_command_code(...)`.
- Route matching and command switches must be typed (`CommandCode`), not raw integers.
- Host command APIs (`CommandClient`, `BridgeCommandApi`) accept `CommandCode` parameters only.
- Prefer enum names (`CommandCode::ACK`, `ErrorCode::INVALID_PAYLOAD_LENGTH`, etc.) over raw/legacy aliases in new internal logic.
