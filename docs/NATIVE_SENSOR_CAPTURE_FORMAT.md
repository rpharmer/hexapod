# Native sensor recording and offline replay

Software-only checkpoint: 2026-10-14. No Pi services or robot hardware were
activated. The format is for diagnostics, not control-qualified evidence.

## Recording

The C++ Yahboom and MTF readers can record original received byte chunks without
opening a network listener. Use an explicit, reviewed device; never run two
readers against the same serial device. Native readers take an exclusive file
lock, but an older tool that ignores that lock can still interfere.

```bash
hexapod-yahboom --capture --confirm-imu-reviewed \
  --serial-device /dev/serial/by-id/YOUR_REVIEWED_IMU \
  --capture-file NEW-imu.jsonl --duration-s 30
hexapod-mtf02p --capture --confirm-uart-reviewed \
  --serial-device /dev/ttyAMA0 --protocol micolink \
  --capture-file NEW-flow.jsonl --duration-s 30
hexapod-sensor-replay NEW-imu.jsonl
hexapod-sensor-replay NEW-flow.jsonl
```

These are instructions for a later approved sensor-only capture, not actions
taken by this batch. MTF requires the reviewed Pi 5 UART/pin configuration.
Capture is bounded to 1–600 seconds; default 30. No device configuration,
calibration, relay, PWM or motor command is sent. Serial is receive-only.
`--serve --capture-file NEW.jsonl` additionally records a bounded authenticated
observation run. Capture-only and serve mode are mutually exclusive.
`--continuous` plus recording is rejected: there is no unbounded disk logger.

The writer creates a new owner-only 0600 regular file, refuses an existing file
or final-component symlink, and never resumes or overwrites a recording. Limits
are 32 MiB per file, 100,000 chunks, 4,096 bytes per chunk and 9,000 bytes per
line. Capture stops on a bound or source fault. Successful finalization flushes
the file to disk; disk-write failure can leave an incomplete file, which replay
rejects rather than silently treating as complete.

## Canonical schema 1

UTF-8 JSON Lines, one canonical object per line, final newline required. Exact
field order and spelling are validated. Do not reformat a file: the digest
covers its original bytes, not a normalized JSON representation.

Header fields, in order:

| Field | Meaning |
| --- | --- |
| schema_version | Exactly 1 |
| format | hexapod_sensor_capture |
| sensor / protocol | yahboom/yahboom; mtf02p/micolink or mtf02p/msp-v2 |
| source_stream | Nonzero 128-bit source UUID, 32 lowercase hex digits |
| clock_domain | Nonzero 128-bit hash of Linux boot and time-namespace identity |
| start_monotonic_us | Positive host steady-clock start, unsigned 64-bit |
| recorded | True for test PTY input; false for unqualified hardware capture |
| time_basis | host_chunk_receipt_not_acquisition |
| qualified_for_control | Always false |

Each chunk contains, in order, `record="chunk"`, consecutive `sequence`
starting at 1, nondecreasing `elapsed_us`, and even-length lowercase `hex`.
Every read chunk is preserved **before decoding**, including noise, corrupt
frames and split/coalesced packets.

The final object contains, in order, `record="end"`, next `sequence`,
`elapsed_us`, `status`, `sha256`, `byte_count`, `chunk_count` and
`qualified_for_control=false`. Status is `complete`, `interrupted` or
`source_fault`. SHA-256 covers the header and every chunk line, including
newlines, but not the footer. Counts, ordering, bounds, time arithmetic, digest,
unknown/duplicate fields and complete finalization are validated.

Checksum detects accidental corruption; it is **not authentication**, a
signature or physical calibration. A deliberately edited file can be re-signed.
Replay always reports recorded provenance, retaining captured provenance
separately; it never promotes hardware captures to live sensor authority.

## Timing and replay limits

`start_monotonic_us + elapsed_us` permits comparison of **host chunk receipt
times** only when clock domains match. Boot/namespace changes require a new
domain. Never subtract timestamps across hosts, treat a receipt time as an
acquisition time, or assume packets in one read were acquired simultaneously.
Sensor ticks remain in the original bytes for later qualified timing analysis.
USB grouping, firmware filters and per-frame acquisition delays remain unknown.

The C++ replayer opens only the bounded regular capture file. It uses the same
native protocol decoders as the producers, reports sequence/age/checksum and
latest decoded values, and opens neither serial nor network. Latest values in a
diagnostic summary are **not fresh measurements**. No automatic reconnect,
playback into the controller or hardware command is available.

Interrupted/source-fault files require `--allow-failed` for diagnosis and remain
unqualified. Missing/truncated footers are rejected even with that option.
No decoded frames is a nonzero result.

## Software gates

`native_sensor_capture_replay` exercises actual native writers on disposable
PTYs for Yahboom, Micolink and MSP v2, then checks deterministic offline replay,
split/noisy input, exclusive creation, owner-only mode, schema/digest/order/count
validation, symlinks, clock-domain/overflow rejection, and actual SIGTERM/source
disconnect finalization. It does not access physical serial devices.

The separate test-local continuous filter uses **exact acquisition-time
synthetic fixtures**, not these receipt-time captures. Bridging the two requires
timing, mounting, interval and uncertainty qualification; this format alone
does not solve those requirements.

## Timing sidecar (software-only, schema 1)

Keep the original capture unchanged. An optional separate JSON object records
timing evidence; validation cannot qualify timing or convert receipt into
acquisition. From the repository root:

```bash
python3 hexapod-server/tools/validate_native_timing_sidecar.py timing.json --capture original.jsonl
```

No serial/network interface is opened. The sidecar is bounded to 1 MiB and
4,096 records. Unknown/duplicate fields, invalid integer domains, duplicate
source/channel identities and qualification claims are rejected. `--capture`
optionally verifies SHA-256 of the **complete original file**, not the capture
footer's digest of header/chunk lines. Hash equality is not authentication,
calibration, native-frame validity or a successful native-capture schema audit.

Required top-level fields:

- `schema_version=1`, `format="hexapod_native_timing_sidecar"`.
- `capture_sha256`: 64 lowercase hex digits, complete capture bytes.
- `captured_provenance`: `physical_unqualified` or `synthetic_fixture`.
- `profile`: `receipt_only`, `bounded_acquisition_unqualified` or
  `synthetic_exact`; the latter requires synthetic provenance.
- `records`: nonempty bounded array.
- `qualified_for_control=false`, `timing_qualified=false`.

Each record has exactly `version=1`, `clock_domain`, `source_stream`,
`source_sequence`, `channel_role`, `basis`, `earliest_end_us`, `latest_end_us`,
and `integration_us`. Domain/stream are nonzero 32-character lowercase hex IDs.
Role is `flow`, `sonar`, `imu_raw`, `imu_quaternion` or `vertical_prior`.
Sequences and times are unsigned 64-bit integers; booleans are not integers.
Raw gyro and quaternion retain separate identities even on one IMU stream.

Time bases match `native_observation_timing.hpp`:

| Basis | Meaning |
| --- | --- |
| `unknown` | All three time/duration fields are zero; no acquisition claim |
| `host_chunk_receipt` | Equal positive end times, zero integration; receipt only |
| `acquisition_bounds_unqualified` | Ordered positive acquisition-end bounds; validity does not certify them |
| `synthetic_exact` | Equal positive acquisition-end times, synthetic fixtures only |

Integration is bounded to 40 ms, and its duration must not underflow the
earliest end time. Cross-clock subtraction is never permitted by the replay
adapter. Receipt-only profiles may contain only unknown/receipt records;
unqualified-bound profiles cannot contain synthetic exact records. The
validator never creates a sidecar or infers a device integration duration.

The test-local native decoder now maps gyro/specific force through an explicit
proper mount, and retains vendor-reference attitude separately from any world
frame. Missing exact synthetic timing, partial channels or missing explicit
synthetic frame alignment prevent construction of a replay fusion context.
Physical acquisition timing and full attitude covariance remain unqualified.
