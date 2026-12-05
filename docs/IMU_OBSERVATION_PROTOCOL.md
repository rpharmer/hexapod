# Observe-only IMU transport and display

Implemented: 2026-09-29. **Host-tested only; actual Pi tests are deferred.**
No physical/replayed sensor data enters the **control estimator**, safety,
gait or navigation. No module settings, actuator packets or production defaults
change. The optional shadow estimate below is diagnostic only. Separately,
the synthetic IMU's body-axis angular conversion and outbound simulator angular
correction have been corrected; see [reference frames](REFERENCE_FRAMES.md#33-server-worldbody-velocity-conversion).
This is a separate off-robot ingress process, not a new `RobotRuntime` sensor.

## Architecture

```text
Pi/Linux sensor host                    off-robot Linux server host
read_imu_linux.py                       observe_imu_server.py
  USB receive-only                       dedicated mutual-TLS sensor listener
       | same-host acquisition JSONL             | loopback display UDP
stream_imu_tls.py -- sensor snapshots ----------+----> visualiser IMU panel

Servo 2040 <--> actuator bridge <--> control server     (unchanged, separate)
```

Recorded testing substitutes `replay_imu_capture.py` for the USB reader. It
opens no serial port and marks every record `provenance="recorded"`. Playback
retains captured values/order and uses new host receipt times at playback,
**not** original sensor acquisition time. Capture SHA-256 is in the startup
record; captures are never changed. It validates the capture and complete
monotonic playback schedule before emitting data. No captured transmit record
is replayed as a device command. The existing Windows bench analyzer accepts
raw captures, not acquisition JSONL or TLS messages.

Shared schema/validation: `hexapod-common/python/imu_observation.py`, reusing
the strict Yahboom decoder. Tools run from the checkout with Python's standard
library; they are not installed/enabled by the actuator service templates.

## Authentication and network boundary

- Separate **TCP 9874**, opt-in; observer binds `127.0.0.1` by default.
  Deliberately choose a Pi-accessible IPv4 bind only for future network trials.
- TLS 1.2 minimum, normal CA/certificate verification. Sender requires the
  explicit server IPv4 to match its certificate **IP subjectAltName**. No DNS,
  insecure fallback, plaintext remote mode or trust-on-first-use.
- Observer requires a valid sensor client certificate **and pins the exact
  provisioned leaf certificate** from `--sensor-cert`. Another CA-authorised
  sensor/server certificate is not sufficient. Pin replacement/rotation is an
  explicit provisioning action; use dedicated sensor credentials.
- Keys must be regular files owned by the running user, mode `0600`/`0400`,
  with no group/other access. This is not protection against root/physical
  access. CA keys remain off the robot. Certificate validity still requires
  correct wall clocks, even though sample ages do not use wall clocks.
- One active sensor connection, one outstanding request; bounded handshake
  and complete-response timeouts. Extra connections cannot become another
  concurrent source. The dedicated `sensor_id` must match on both sides.
- Display output is bounded, nonblocking UDP to **127.0.0.1 only**. This is the
  visualiser's existing unauthenticated local diagnostic channel, not another
  control/security boundary. The UI's TLS label is the observer's report,
  not independent verification of UDP provenance. Protect the local machine;
  no sensor packet can authorize/arm motion or refresh robot-control status.

No production credentials, service units, firewall rules or live listeners are deployed
automatically. The test suite generates disposable certificates in temporary
directories, never production credentials. No powered-robot approval follows
from host tests.

## Wire schema and freshness

Messages are UTF-8 JSON objects prefixed by a **4-byte network-order length**,
1–8192 bytes. Reject duplicate fields, invalid JSON, non-finite numeric values,
wrong schema/identity/nonce, oversize/incomplete frames and timeout. Each new
TLS connection has a random 128-bit `session_id`; each request has a fresh
128-bit `request_id`. There are no unsolicited push/replayed network records.

Request fields:

```json
{"schema_version":1,"type":"imu_observation_request","session_id":"32 lowercase hex characters","request_id":"32 lowercase hex characters"}
```

Response has exactly `schema_version=1`, `type="imu_observation_response"`,
matching session/request IDs, configured `sensor_id`, and a `snapshot`:

- Source stream UUID, source reconnect epoch, record sequence/gap count,
  connection/reason and `provenance` (`live_unqualified` or `recorded`).
- Always `frame="sensor_unmapped"`, `qualified_for_control=false`.
- Four independent channels: `0x04`, `0x16`, `0x26`, `0x32`. Each has its
  reported source state and either no sample or a latest sample containing
  wire bytes, unchanged values, frame sequence, validity reason and
  **source-host monotonic receipt age**. These are not fused simultaneous
  measurements. Optional barometer absence cannot fabricate a reading.

The sender consumes acquisition JSONL **on the same Linux host/monotonic clock
as its reader**. It drains input independently of the network and stores only
four latest samples plus bounded identity history. It rejects source ordering,
closed/reused epochs, wrong frames/scales/values and future source timestamps.
Status metadata may invalidate a missed sample; it cannot refresh one. EOF,
malformed input and source disconnect clear readings. A reconnect never joins
old partial packets. TLS reconnection obtains a new request/session, not an
old queued response; surviving source samples are re-aged, never rejuvenated.

For each response the observer recomputes:

```text
receipt_age_upper_ms = source_host_receipt_age_ms + entire_request_round_trip_ms
```

The request starts before the client snapshots data and ends after the full
response arrives. Adding its entire RTT conservatively includes request,
processing and response delay without equating host clock origins. It relies
on correctly functioning monotonic clock rates; clock accuracy remains
unqualified. It does **not** bound USB/sensor acquisition latency, prove same-
acquisition packets or establish control freshness. Default 200 ms is an
observation policy, not a safety deadline. A delayed reply can be stale even
if its claimed source age is zero. Timeout/failure clears the observer's
published values instead of keeping an apparently live sample.

Before publication, observer redecodes each wire frame and validates checksum,
length, channel, payload/value agreement and finite values. Zero/non-finite
quaternions are invalid; finite non-unit quaternions are preserved. Signed SI
decoding is unchanged. Values are ordered from the decoded wire, not arbitrary
JSON key order. Stale historical values may display with explicit stale state;
disconnect/error packets have no values.

## Visualiser packet and panel

Display packet type `imu_observation`, schema 1, includes process-unique
`observer_id`, increasing observer sequence, source identity/epoch/provenance,
transport/authentication report, RTT, threshold and independent channel
states/ages. A `fresh_mask` uses raw/quaternion/Euler/barometer bits 0–3.
Array order:

| Field | Ordered values |
|---|---|
| `imu_raw_values` | Acceleration XYZ m/s², gyro XYZ rad/s, magnetic XYZ vendor-scaled units |
| `imu_quaternion_values` | w, x, y, z; not normalised |
| `imu_euler_values` | roll, pitch, yaw in radians |
| `imu_barometer_values` | Startup-relative height m, temperature °C, pressure Pa, startup reference Pa |

Packets include `observer_send_monotonic_ms`. The visualiser must run alongside
the observer **on the same Linux host/shared monotonic clock**, and adds local
elapsed time to ages. It rejects future publications, reordered packets and
invalid masks/dimensions/frame/qualification. Ages expire even if no new UDP
packets arrive; loopback queue delay cannot make an old packet fresh. Unsupported
clock arrangements (for example a Windows UI receiving WSL timestamps) are
not qualified; do not reinterpret timestamps to bypass the check.

Open **Physical IMU (observe only)** in the Control Room and enable its
separate window, or launch with `--imu-panel`. It shows source,
recorded/live-unqualified provenance, authentication report, per-channel ages,
XYZ readings, quaternion/Euler and barometer. Observer silence is separate
from reader/USB disconnection and robot bus status. Sensor data has its own
state; it never draws an authoritative body orientation, changes estimated
pose or refreshes navigation/control telemetry. Mounting and heading remain
unqualified.

`--observe-only` prevents the visualiser from creating a command socket or
sending any scenario/navigation/motion request, including the automatic
startup scenario query. It does not change an existing server's authority or
turn a normal viewer into a safety stop. This option is recommended for IMU
display review; existing normal launches remain command-capable.

## One-command local recorded preview

Run from repo root on Linux/WSL, with the visualiser already built:

```bash
python3 scripts/preview_imu_recording.py /path/to/EXISTING-CAPTURE.jsonl
# Example with the existing local ignored bench capture:
python3 scripts/preview_imu_recording.py \
  hexapod-pi-bridge/captures/2026-09-26-com3-readonly-01.jsonl
```

This explicit **recorded-only** launcher validates the whole capture and
playback schedule before starting anything, then creates a disposable local
test CA and separate signed server/client certificates. Keys are private in
a temporary directory; they are never production credentials. OpenSSL CLI
and Python standard library are required. No dependencies are installed and
no build happens automatically.

The actual TLS sender/observer run on random **127.0.0.1** ports. The launcher
relays their bounded display packets to an isolated UDP port and starts the
viewer with `--observe-only --imu-panel`. It starts no robot server, opens no
serial/USB device and replays no recorded transmit commands. The UI working
directory is temporary, so existing `imgui.ini` layouts are preserved. A port
startup conflict fails rather than replacing another process/listener.

| Preview option | Meaning |
|---|---|
| Positional capture | Required existing bench JSONL, read-only; no auto-selection or looping |
| `--duration-s 30` | Preview duration after launch, 1–600 s; closes processes at the deadline |
| `--no-window` | Host transport check without a visualiser; packets are not sent to another viewer |
| `--shadow-output NEW_PATH` | Opt in to diagnostic shadow-estimate JSONL; parent must exist, file is created mode `0600`, existing files are never overwritten; retained after cleanup |
| `--render-dir EXISTING_EMPTY_DIR` | Render one actually received all-channel recorded packet through `test_imu_panel`; requires that built target and Linux graphical/OpenGL support |
| `--help` | No capture access, keys, sockets or window |

Window close, Ctrl+C/SIGTERM or expiry stops/waits all children and removes
the temporary keys/layout/log. EOF clears source readings while TLS can remain
connected; this is **not** a live-health indication. A final JSON summary
records observed fresh-channel mask, whether recorded end was seen, capture
checksum preservation and `qualified_for_control=false`. An early user stop
can legitimately observe no data; the summary is not a physical acceptance
gate. A requested render fails if no all-channel packet arrives. Captures
without barometer can still be previewed normally.

For a hardware-free shadow-estimator review, use a new output path:

```bash
python3 scripts/preview_imu_recording.py /path/to/EXISTING-CAPTURE.jsonl \
  --no-window --duration-s 15 --shadow-output /path/to/NEW-SHADOW.jsonl
```

## Shared source contract and optional shadow estimator

`hexapod-common/python/imu_source.py` provides an immutable, typed observation
sample. It carries sensor/stream/epoch identity, raw-frame sequence, SI accel
and gyro, server observation time and a conservative receipt-age upper bound.
It rechecks decoded wire/value agreement and accepts only recent, authenticated,
unqualified raw `0x04` frames. Euler, quaternion and barometer channels are not
silently treated as simultaneous inputs. It never constructs a control state.

Source names match `hexapod-server/include/sensors/imu_source.hpp`:
`unknown`, `physics_simulation`, `contact_plane_synthetic`, `test_injection`,
`physical_unqualified`, `recorded`. C++ `ImuSample.source` is internal provenance,
not a new wire field, qualification or motion permission. Frozen replay formats
are unchanged. The simulator protocol carries ideal IMU acceleration
kinematics introduced in revision 2. Build server and simulator together. The authenticated
physical-observation wire schema is still version 1 and unchanged.

The separate observer can opt into `tools/imu_shadow.py`; default is **off**:

| Observer option | Meaning |
|---|---|
| `--shadow-jsonl` | Emit independent diagnostic estimates to stdout; startup banner goes to stderr |
| `--shadow-mounting-quaternion W X Y Z` | Explicit assumed sensor-to-server-body rotation, unit quaternion within `1e-6`; requires shadow mode |
| `--shadow-tilt-tau-s SECONDS` | Gravity tilt-correction time constant, default `0.5`, range `0.01–60`; requires shadow mode |

For example, append `--shadow-jsonl` to the credentialed observer invocation
below. Mounting is **not** inferred: without a supplied rotation the estimate
frame is `sensor_unmapped`; with one it is `server_body_assumed`, with
`mounting_verified=false`. Passing a rotation cannot qualify the sensor.

The experimental complementary estimate integrates raw gyro and corrects tilt
using gravity only when acceleration magnitude is within 15% of standard g.
Initialisation requires that gravity check. Yaw starts arbitrarily and remains
relative/unqualified: it does not use the magnetometer or the module's fused
quaternion/Euler. This filter is not an independently validated heading source.

There is no sensor acquisition clock in this protocol. Integration uses
**server poll elapsed time**, explicitly labelled `server_poll_not_sensor_acquisition`.
Repeated raw-frame sequences neither integrate again nor refresh freshness;
changed values at the same sequence are rejected. Large gaps (over the smaller
of the stale threshold and 200 ms), stale/invalid samples, disconnects,
clock reversal and source/epoch changes clear the estimate. Old epochs and
recently retired identities cannot revive it. Network/scheduling jitter remains
a limitation, not something this shadow estimate measures away.

The Python sample additionally permits `acquisition_time_ms` and
`acquisition_clock="simulation_time"` **only** for an explicit same-clock
`physics_simulation` test source. These are not physical-observation wire fields;
physical/recorded samples with them are rejected. Only the analytic-test
`observe_simulated()` entry uses them. It cannot be selected by the TLS observer
or recorded-preview launcher. This does not retrofit acquisition timestamps
onto the USB module or qualify its timing.

JSONL includes `shadow_only=true`, `qualified_for_control=false`, source
identity, sequence, estimate frame, assumed mounting, time constant, receipt age,
gravity-correction use, integration interval and reset/reason fields. Available
estimates include unit quaternion and roll/pitch/relative yaw; unavailable
records contain **no orientation**, rather than holding it as apparently live.
Output has a bounded 65,536-byte queue plus one bounded in-flight record;
non-reading consumers cannot block sensor polling. Pending old records are
discarded on invalidation, though an already in-flight record may finish first.
Sequence and publication times identify that ordering. A closed output pipe
stops the observer cleanly with failure instead of silently dropping all logs.

The existing loopback visualiser packets remain **raw observation packets**;
the shadow result does not replace vendor quaternion, draw robot attitude,
feed `RobotRuntime`, refresh bus health or change commands. Physical deployment,
mounting, acquisition timing and active estimator integration remain separate
unclosed gates. The recorded launcher only enables this path when explicitly
given `--shadow-output`; advanced mounting/filter settings use the observer CLI.

## Host-only analytic timing campaign

From repo root, with Python's standard library; no device, network endpoint,
live physics process or control consumer is opened:

```bash
# Zero-noise independent 25 Hz samples, observed at 200 Hz.
python3 hexapod-server/tools/imu_timing_campaign.py --case stand --require-accuracy
# Explicit delayed/jittered challenge; NEW files, existing parent directory.
python3 hexapod-server/tools/imu_timing_campaign.py --profile jitter \
  --control-hz 240 --output /path/to/NEW-SUMMARY.jsonl \
  --trace-output /path/to/NEW-TRACE.jsonl
# All analytic cases, including expected acceleration-induced false tilt.
python3 hexapod-server/tools/imu_timing_campaign.py
```

The source knows body-to-world attitude, body gyro and COM world acceleration.
Specific force is `Rᵀ(a - g)` in the analytic body frame. This is independent
analytic truth, **not** a second rigid-contact model, live-physics replay or
hardware-accurate sensor specification. Sampling occurs on the shared simulated
clock independently of polling; repeated frames retain timestamps/age. Queue
capacity is bounded (internal default 1024); dropped/reordered/old-epoch frames
cannot rejuvenate freshness. Simulation times are represented to 1 ns.

| Runner option | Default / meaning |
|---|---|
| `--case` | `all` retains stand, static_tilt, tilt_rotation, yaw_turn, acceleration_stop; tilted_acceleration and accelerated_start are additional explicitly selected cases |
| `--profile` | `baseline`, faults off; `delay`: 80 ms; `jitter`: 30±20 ms; `dropout`: acquisition gap 1000–1400 ms; `restart`: epoch change at 1500 ms plus 80 ms delay |
| `--sample-hz`, `--control-hz` | 25 / 200; each 1–1000 Hz |
| `--duration-s` | 6; 1–60 seconds |
| `--delay-ms`, `--jitter-ms` | Optional profile overrides, each 0–5000 ms; uniform jitter, total delay clamped non-negative |
| `--seed` | 0; uint32, separate per-acquisition noise/transit RNGs |
| `--gyro-bias-radps X Y Z`, `--accel-bias-mps2 X Y Z` | Zero; explicit SI triples, each component −100…100 |
| `--gyro-noise-std-radps`, `--accel-noise-std-mps2` | Zero; independent per-axis Gaussian std, bounds 0–10 rad/s and 0–100 m/s² |
| `--output`, `--trace-output` | Optional distinct NEW summary/per-poll JSONL files, mode 0600; no overwrite |
| `--require-accuracy` | Default off; return 1 if any selected diagnostic 2° screen fails. Default runs retain failing measurements with exit 0; configuration/output errors fail regardless. |

Freshness is 200 ms in these profiles; no physical/control stale threshold is
changed. The shadow filter remains τ=0.5 s with ±15%-g magnitude acceptance.
The baseline gyro update uses **simulated acquisition intervals**, not jittered
poll intervals. Baseline applies no prediction between samples. Summaries distinguish
current-time and acquisition-time tilt/relative-yaw errors; relative heading
re-anchors only after attitude reset/source change, not temporary prediction
withholding, and does not recover absolute yaw.
Records include all settings, source counts, reset/age data, tree revision/dirty
state and source SHA-256s; traces add truth and every polled estimate. Reported
p99 is this Python shadow update only, **not** physics-step performance.

Known diagnostic failures, now regression-tested: horizontal acceleration of
1.5 m/s² produces 8.6–8.7° false tilt while passing the magnitude check; a 400 ms
dropout produces about 3.6° relative-yaw lag before expiry. Recovery removes the
stale estimate and resumes a new relative heading; it does not qualify accuracy.
These failures are preserved in results, not hidden by tuning gates. See the
[campaign scorecard](HARDWARE_IMU_CAMPAIGN.md#host-only-sampling-and-estimator-timing--2026-09-29).

To repeat the bounded 100-case campaign into a new directory:

```bash
imu_timing_dir=$(mktemp -d /tmp/hexapod-imu-timing.XXXXXX)
for profile in baseline delay jitter dropout restart; do
  for hz in 120 200 240 480; do
    python3 hexapod-server/tools/imu_timing_campaign.py --profile "$profile" \
      --control-hz "$hz" --output "$imu_timing_dir/$profile-$hz.jsonl"
  done
done
```

### Motion-aware candidate: explicit auxiliary input, not a physical option

The separate `imu_motion_shadow.py` prototype is available **only** through
this analytic runner. The TLS physical observer and recorded preview do not
import/enable it. Baseline remains the default; a candidate with no auxiliary
motion input cannot initialise gravity and returns no orientation.

```bash
python3 hexapod-server/tools/imu_timing_campaign.py --estimator motion-aware \
  --motion-evidence fixture-velocity --case acceleration_stop --require-accuracy
python3 hexapod-server/tools/imu_timing_campaign.py --estimator motion-aware \
  --motion-evidence fixture-velocity --profile dropout
# Explicit missing/unreliable-evidence screens; these diagnostic runs fail accuracy.
python3 hexapod-server/tools/imu_timing_campaign.py --estimator motion-aware
python3 hexapod-server/tools/imu_timing_campaign.py --estimator motion-aware \
  --motion-evidence fixture-velocity --motion-error-bound-mps2 5
```

`fixture-velocity` supplies the analytic right derivative of an independently
declared piecewise body-velocity program. It reads only source identity,
sequence and acquisition time—not IMU values, true orientation, reference
quaternion or robot commands. It is **ideal prescribed auxiliary evidence**,
not measured odometry, a causal noisy-velocity differentiator or proof that a
real auxiliary sensor exists. The fixture uses the same assumed body axes and
exact acquisition time; missing, mismatched, rewritten or high-error evidence
cannot silently become zero acceleration. Physical sources cannot claim this
clock/frame. The real sensor mounting and acquisition timing remain unqualified.
The cases have fixed orientation during translation or zero translation during
rotation, and the modeled sensor is at COM. General rotating-body velocity
requires the transport term `omega × velocity_body`; an offset sensor also
requires its rotational lever-arm acceleration. Neither is implicitly supplied
by this limited velocity fixture or a commanded body velocity.

The candidate subtracts this explicit body acceleration from specific force
and validates the remaining gravity magnitude/direction against its assumptions.
It then projects tilt onto that gravity direction. Unlike the baseline filter,
this is an **exact tilt projection**, not a τ retune; it sacrifices noise
attenuation and cannot observe absolute heading. Past acquisition intervals use
the **previous** gyro rate (causal zero-order hold); predictions use the latest
rate. Current predictions are derived from, never fed back into, acquisition
state. No repeated frame rejuvenates age or repeats a correction.

| Experimental option | Default / bounds |
|---|---|
| `--estimator` | `baseline`; `motion-aware` is explicit test-only opt-in |
| `--motion-evidence` | `none`; `fixture-velocity` is explicit ideal auxiliary input, never a hidden fallback |
| `--prediction-ms` | 100; 0–200. At/beyond the horizon no current or acquisition quaternion is published; 0 allows acquisition-time output only |
| `--motion-error-bound-mps2` | 0.02; 0–100, assumed auxiliary acceleration-vector error |
| `--accel-error-bound-mps2` | 0.05; 0–g/2, assumed accelerometer-vector error |
| `--gyro-error-bound-radps` | 0.02; 0–10, used for the sampled-rate consistency check, not a yaw/covariance claim |
| `--max-true-angular-rate-radps` | 2; 0.01–20, assumed unobserved true body-rate bound for the analytic experiment, **not** a physical solver/safety limit |
| `--max-tilt-uncertainty-deg` | 20; 0.01–180. Larger conditional tilt envelopes withhold orientation |

These extra options require `--estimator motion-aware`; they add no server
configuration/wire fields. Error bounds are assumed **Euclidean vector bounds**,
not per-axis Gaussian standard deviations, measured calibration, EKF covariance
or statistical confidence. With total acceleration error `E` and compensated
gravity magnitude `n`, acquisition tilt uncertainty is `asin(E/n)` (`E<n`).
Between observations, the conservative envelope grows by
`(max_true_rate + |held_gyro|) × elapsed_time`; it does not assume future motion
is constant merely because the last gyro reading was zero. Gravity direction
innovations outside the prior-plus-observation envelope are rejected. Sampled
rate above the assumed true-rate-plus-error envelope invalidates the estimate.

Outputs add motion provenance/error/state, gravity residual/innovation,
prediction age/use, attitude generation, conditional current tilt bound and
all assumptions. Available outputs distinguish acquisition quaternion from
current predicted quaternion. Unavailable outputs contain neither orientation.
`uncertainty_qualified=false`, `qualified_for_control=false` and
`absolute_heading_observable=false` remain explicit. Summaries score conditional
tilt-envelope coverage and **availability fraction separately**: a 2° accuracy
pass on retained estimates must not hide withheld samples. Temporary withholding
does not re-anchor the yaw score; actual resets still start a new relative heading.

Known remaining limitations: ideal-aided accuracy is encouraging, but 80 ms
delay causes approximately 51% withholding at the 100 ms horizon. Projection is
noisier than the complementary baseline. A seed-9 0.05 m/s² per-axis noise test
violates the unqualified default envelope despite errors remaining below 2°.
A self-consistent **false** auxiliary zero-error claim at startup cannot be
independently detected from this IMU; a regression counterexample preserves this
observability limit. Do not promote the candidate, widen bounds merely to pass,
or feed commanded velocity as measured acceleration. [Campaign and next design
steps](HARDWARE_IMU_CAMPAIGN.md#motion-aware-shadow-experiment--2026-09-29).

For layout/render QA without playback:

```bash
# No graphical display needed: waiting/fresh/stale/invalid/disconnected/silent/narrow layouts.
hexapod-opengl-visualiser/build/test_imu_panel
# Optional OpenGL framebuffer captures (new directory, no overwrite):
imu_qa_dir=$(mktemp -d /tmp/hexapod-imu-qa.XXXXXX)
hexapod-opengl-visualiser/build/test_imu_panel --render-dir "$imu_qa_dir"
```

The QA target's additional `--packet-stdin` takes a genuine observer display
JSON packet, validates it with the production parser, and renders that packet
instead of the synthetic layout cases. It writes bottom-to-top-corrected RGB
PPM images; converting them to PNG for inspection does not modify readings.
Screenshots alone do not qualify sensor axes, heading, clock accuracy or control.

### Noise-aware candidate: sampled, delayed velocity

Explicit analytic-only selection, run from repo root:

```sh
python3 hexapod-server/tools/imu_timing_campaign.py \
  --estimator noise-aware --motion-evidence sampled-velocity \
  --case smooth_acceleration --accel-noise-std-mps2 .05 \
  --gyro-noise-std-radps .001 --seed 9 --require-accuracy
```

The baseline and `motion-aware` projection remain unchanged and available for
comparison. This branch is not reachable from physical observation, recorded
preview, RobotRuntime or motor commands. No protocol or live sensor default
changes. `--case all` still means the original five cases; smooth acceleration
is deliberately selected separately.

Auxiliary velocity is generated independently from a prescribed velocity
program, not IMU readings, the analytic derivative, reference attitude or
commanded robot velocity. It has separate acquisition, noise RNG and delivery.
Its finite difference uses scheduled endpoints bracketing IMU acquisition;
both endpoints must actually arrive before fusion. Late packets wait in bounded
queues; old samples never get refreshed timestamps. Selection does not vary
with polling cadence or delivery order. The streams have an explicitly shared
simulation clock/restart schedule, **not implemented physical synchronization**.
Clock offset is an injected recorded-time error, not corrected using hidden truth.

| Additional option | Experiment default / meaning |
|---|---|
| `--velocity-hz` | 25 Hz independently acquired velocity |
| `--velocity-delay-ms`, `--velocity-jitter-ms` | 40 ms / 0 ms independent transport |
| `--derivative-window-ms` | 80 ms requested centered difference; actual scheduled endpoints can widen it, at most 200 ms |
| `--velocity-noise-std-mps` | 0.002 m/s per-axis generated Gaussian noise |
| `--velocity-noise-assumed-mps` | 0.002 m/s per-axis **declared** noise, not fit to results |
| `--accel-noise-assumed-mps2`, `--gyro-noise-assumed-radps` | 0.05 m/s² / 0.001 rad/s per-axis declared noise; independent of generator flags |
| `--velocity-timestamp-offset-ms` | 0 ms injected velocity clock error |
| `--timestamp-uncertainty-ms` | 0 ms assumed endpoint timing error bound; does not remove injected offset |
| `--motion-jerk-bound-mps3`, `--motion-accel-bound-mps2` | 10 m/s³ / 3 m/s² declared differentiation/timing assumptions |
| `--noise-tube-sigma` | 3; assumed per-observation noise radius multiplier, **not calibrated confidence** |
| `--fusion-tau-s` | 0.5 s smoothed gravity correction, inherited from the baseline experiment |

The existing prediction/hard-error/rate/tilt-limit options also apply. Ideal
`--motion-error-bound-mps2` is rejected here rather than silently ignored.
All additional options require the explicit `noise-aware` branch. Private
non-overwriting JSONL and optional accuracy-failure exit behavior are unchanged.

For endpoint span `h`, velocity-noise acceleration standard deviation per axis
is `sqrt(2)*sigma_velocity/h`. The temporal radius is
`J*(before²+after²)/(2*h) + 2*A*timestamp_uncertainty/h`. This assumes bounded
acceleration derivative and acceleration magnitude. The gravity observation
radius adds accelerometer hard-error allowance and
`k*sqrt(3)*hypot(sigma_accel,sigma_derivative)`. Angular-rate sample checking adds
the declared gyro-noise radius to the existing sampled-rate error allowance.
Gaussian noise is unbounded: these are explicitly assumed **noise tubes**, not
guaranteed vector bounds, fitted covariance or simultaneous confidence coverage.
The `hypot` combination assumes independent IMU/velocity noise and independent
endpoint samples, as generated here. Real cross-sensor correlation, colored
noise, drift and outliers are not qualified by this model.

Acquisition attitude uses causal previous-gyro propagation and fractional
gravity correction `alpha=1-exp(-dt/tau)`. Uncertainty uses two triangle
inequalities around prior/corrected observation, **not independence-based
recursive covariance shrinkage** of overlapping derivatives. Current prediction
is derived anew, never fed back. Trace includes differentiation endpoints,
noise/temporal radius, correction weight and all parameters. Summary separately
audits auxiliary error against analytic truth **after estimation**. That truth
is not available to the evidence source/filter. An auxiliary-radius violation
fails the diagnostic even when attitude is accurate; availability is separate.

Restrictions: sensor at COM, body velocity in assumed aligned axes, and zero
transport term (`omega × v_body`). Current fixtures either translate with fixed
attitude or rotate without translating. Real body-velocity aiding needs transport,
mount and lever-arm treatment. Abrupt acceleration violates the smoothness
assumption; missed/late evidence cannot imply stationary motion. Large noise,
clock errors and delayed endpoints can yield **zero available estimates** under
the unchanged 100 ms horizon. Startup wrong evidence and yaw bias remain
unresolved. [Results and next decision](HARDWARE_IMU_CAMPAIGN.md#noise-aware-sampled-velocity-experiment--2026-09-29).

### Direct-velocity candidate: test-local error-state fusion

Run from repo root, with no connected device or control process:

```sh
python3 hexapod-server/tools/imu_timing_campaign.py \
  --estimator direct-velocity --motion-evidence point-velocity \
  --case rotating_translation --sensor-point-body-m .05 0 0 \
  --accel-noise-std-mps2 .05 --gyro-noise-std-radps .001 \
  --seed 9 --require-accuracy
```

This analytic-runner branch is explicit and synthetic-only. The baseline remains
the runner default. It has no physical observer, Pi, navigation or actuator
entry point. A **separate test-only** physics-sim state capture now exercises
the same shadow filter with simulated chassis kinematics; it is not selected by
this CLI. `--case all` still selects the original five cases;
`rotating_translation`, `smooth_acceleration` and `accelerated_start` must be
requested by name. `--output NEW_PATH` and `--trace-output NEW_PATH` retain the
existing private, non-overwriting JSONL behaviour. Run the focused host test
with `python3 hexapod-server/tests/test_imu_velocity_shadow.py` or the
`imu_velocity_shadow` CTest after configuring server tests.

The independent auxiliary source gives world-frame velocity **at the declared
IMU point**, not a differentiated velocity or an inferred acceleration. It
samples at its own 25 Hz cadence, with separate noise/delivery RNG. A typed
packet carries source identity, epoch, sequence, acquisition/delivery time,
frame and point. The filter rejects mismatched streams/points, duplicate
rewrites and undelivered data; only packets inside bounded acquisition-time
history can trigger replay. An IMU interval split by a velocity event retains
the same held-sample IMU-noise nuisance states rather than treating both halves
as independent readings. Current attitude is propagated within the unchanged
100 ms horizon, never fed back as the next acquisition state.

The error-state prototype estimates point velocity, quaternion attitude and
accelerometer/gyro biases. It assumes initially broad tilt/heading uncertainty,
white zero-mean velocity noise, sensor bias random walks and a shared synthetic
world clock. Four mutually consistent velocity packets spanning at least
120 ms, four coherent IMU frames and acceleration magnitude near gravity permit
*initial* gravity alignment. This condition is not proof of actual rest; an
intentionally false stationary aid makes the output wrong and keeps the
diagnostic red. No ongoing velocity differentiation or oracle acceleration is
used. Yaw remains a gauge: an unsurveyed velocity frame is not claimed as
absolute heading and Z-gyro bias remains a negative case. The covariance and
three-sigma tilt tube are **assumed**, not calibrated sensor confidence, and
local linearisation is not a large-heading solution.

Each velocity packet now requires an explicit uncertainty declaration and has
a source quality state; replay requires that state explicitly too.
Non-nominal quality or an innovation rejection immediately withholds aiding and
tilt. One isolated rejection may recover on a fresh accepted packet; three
consecutive post-bootstrap rejections within 250 ms quarantine that source
epoch until it changes. Initial unaligned innovations cannot quarantine a
source. A new epoch requires a new bootstrap, and after a source loss/change
that bootstrap also requires a four-sample window under 0.05 m/s point speed
and 0.1 rad/s gyro magnitude; gravity alignment uses the window's per-axis
median acceleration instead of a possibly vibrated final frame. These are
conservative **test-only** assumptions,
not proof of true rest or sensor calibration.
`velocity_aiding_valid`, `tilt_valid`, and `heading_valid` are separate snapshot
flags; heading remains false throughout this candidate. A producer cannot
claim better precision than the configured velocity-noise floor. These checks
still cannot detect an internally consistent, wrong source on their own.
The bootstrap uncertainty cap is a conservative synthetic assumption: at
120 ms, its three-sigma independent-difference scale is about 0.037 m/s,
equivalent to roughly 0.31 m/s². It is not a calibration of an actual source.
`velocity_nis_count`, `velocity_nis_mean` and
`velocity_nis_over_chi2_95` are diagnostic three-axis innovation statistics,
not a calibrated confidence claim. On the present ten-seed stand fixture, NIS
mean is only 0.075–0.092 against a chi-square(3) ideal mean of 3; the covariance
model remains unqualified despite the angle screen passing.

The physics-sim integration case uses a second declared velocity frame,
`simulated_server_inertial_world` / `physics-sim-server-world-v1`. Its input is
the simulator's completed-step chassis twist and orientation; a test-only
sampler applies the reflected sim-to-server basis and the IMU-point lever arm,
then delays/noises the velocity observation on its own 25 Hz stream. The
simulator pose is accessible only to the test scorer, not to the estimator.
The original analytic fixture remains `analytic_inertial_world_assumed` /
`analytic-world-v1`; a stream cannot switch between those frame contracts.
Neither frame asserts an independently measured physical world velocity.
[Capture, focused CTest and remaining gates](HARDWARE_IMU_CAMPAIGN.md#temporary-physics-sim-velocity-feed--2026-09-29).
The live motion case uses RobotRuntime's production gait through the existing
walk-distance test harness, then reconstructs those simulator states from its
server-frame body pose/twist and ideal COM IMU for test-only sampling. Its
forward/stop/turn sequence is scored at the 5 ms bus cadence; nonzero mount
offset is excluded from this bridge-derived trace because angular acceleration
at that displaced point was not exported. No state position or true attitude
enters the filter; those fields remain solely in the test scorer. The earlier
raw-state capture separately checks the offset-point terms. The Python shadow
p99 was near the 5 ms period before the standard-library matrix-dot fast path.
On WSL Python 3.14, the isolated three-run p99 is now about 2.0 ms; older
Python uses the portable slower path. Neither result is Pi or native real-time
qualification.

| Additional flag | Default / meaning |
|---|---|
| `--sensor-point-body-m X Y Z` | `(0,0,0)` m, explicit body-frame IMU offset; only direct candidate accepts nonzero offset |
| `--velocity-hz`, `--velocity-delay-ms`, `--velocity-jitter-ms` | 25 Hz, 40 ms, 0 ms; independent synthetic auxiliary acquisition/delivery |
| `--velocity-noise-std-mps`, `--velocity-noise-assumed-mps` | 0.002 m/s per axis, actual generator vs separately declared filter model |
| `--accel-noise-assumed-mps2`, `--gyro-noise-assumed-radps` | 0.05 m/s² and 0.001 rad/s per axis; filter assumptions, not live IMU calibration |
| `--accel-model-std-mps2`, `--gyro-model-std-radps` | 0.5 m/s² and 0.02 rad/s; additional held-input model uncertainty |
| `--initial-tilt-std-deg`, `--initial-accel-bias-std-mps2`, `--initial-gyro-bias-std-radps` | 30°, 0.1 m/s², 0.02 rad/s assumed initial uncertainty |
| `--accel-bias-walk-mps2`, `--gyro-bias-walk-radps` | 0.005 m/s² and 0.0005 rad/s per √second, synthetic random-walk model |
| `--velocity-innovation-gate`, `--history-ms` | 25 assumed-NIS units, 300 ms replay window |
| `--bootstrap-max-velocity-std-mps` | 0.005 m/s maximum declared per-axis aiding noise for quiet-window tilt bootstrap; higher-noise aiding can still be tracked but cannot establish startup tilt |
| `--velocity-colored-rho`, `--velocity-outlier-mps`, `--velocity-drift-mps2` | zero; **generator-only model-violation challenges**, never silently incorporated into filter covariance |

The source generator includes the point's rotational `ω × r` velocity and the
IMU generator's `α × r + ω × (ω × r)` acceleration. These are analytic fixture
terms, **not a surveyed physical mount**. The stepped-yaw fixture rejects a
nonzero offset because angular acceleration is undefined at its rate steps.
`rotating_translation` provides a smooth combined-motion case. The assumed
velocity frame is world-aligned; a real body-frame velocity source would need
an explicit rotation and body/point transport model. Synthetic acquisition
times do not establish real multi-device clock synchronisation.

The diagnostic independently checks available-estimate tilt/yaw, stale output,
an assumed tilt covariance tube and model challenges. It reports availability
and acquisition/current errors separately. Colored/outlier/drift or
underreported-noise injection fails the full diagnostic even when the angle
happens to be below 2°. `accelerated_start` and a 500 ms aiding delay have
zero available estimates; dynamic restart/dropout and yaw-bias challenges also
remain unqualified. After the four-sample bootstrap, the dynamic restart and
dropout fixtures pass the **conditional** angle screen by withholding output,
but availability falls to 36.3% and 66.4%. Host Python timing is not the
real-time production physics budget.
[Measured results and explicit decision](HARDWARE_IMU_CAMPAIGN.md#direct-point-velocity-fusion-experiment--2026-09-29).

#### Strict measurement replay (no reference pose)

From repo root:

```sh
python3 hexapod-server/tools/imu_velocity_replay.py \
  hexapod-server/tests/fixtures/imu_velocity_stand_replay_v1.json
```

`--poll-hz 200`, `--duration-ms 560`, and `--output NEW_PRIVATE_JSON` are
optional. The CLI does not open a device or control socket; `--output` creates
a mode-0600 file and refuses overwrite. Its versioned JSON input must declare
`synthetic_measured_replay_not_hardware`, one simulation acquisition clock, one
assumed inertial world frame and one body-frame IMU point. Every event carries
kind, epoch, sequence, acquisition and delivery time. Velocity events also
carry a per-packet standard-deviation declaration and a quality/reason state.
Wrong provenance, duplicate IDs/JSON keys, non-finite values, incomplete data,
future delivery, or a different clock/frame fails validation. There is no
truth pose in the fixture and the summary explicitly says
`truth_available=false`, so this run cannot establish accuracy.

The [replay campaign](HARDWARE_IMU_CAMPAIGN.md#measurement-contract-replay-batch--2026-09-29)
records quality faults, outliers, restart and clock-offset limitations. This
is a preparatory contract for a *future* physically attainable velocity source;
it is not a physical adapter, odometry algorithm, or permission to infer a
physical acquisition timestamp from USB receipt age.

## Run from repo root (Linux/WSL, recorded bench first)

Provision certificate files separately; placeholders below are not usable
credentials. The observer server certificate needs serverAuth/IP SAN; the
sensor certificate needs clientAuth and the exact observer pin. Close unrelated
serial tools before any later live-reader run. For observation, start the
visualiser with `--observe-only --imu-panel` on the selected display UDP port.

In another terminal on the **server host**:

```bash
python3 hexapod-server/tools/observe_imu_server.py \
  --sensor-ca /secure/sensor-ca.pem --sensor-cert /secure/sensor-leaf.pem \
  --server-cert /secure/observer-ip-san.pem --server-key /secure/observer.key
```

On the same host for recorded tests, or the future sensor host for the sender:

```bash
python3 hexapod-pi-bridge/tools/replay_imu_capture.py \
  hexapod-pi-bridge/captures/EXISTING-CAPTURE.jsonl | \
python3 hexapod-pi-bridge/tools/stream_imu_tls.py \
  --server-host 127.0.0.1 --server-ca /secure/observer-ca.pem \
  --sensor-cert /secure/sensor-leaf.pem --sensor-key /secure/sensor.key
```

Replace loopback with the observer's certified IPv4 for future remote trials.
The sender keeps reporting reader EOF/disconnected after playback; Ctrl+C stops
the pipeline, and separately stop the observer. It does not repeat a capture
automatically. A live source substitutes `read_imu_linux.py --serial-device
/dev/serial/by-id/VERIFIED_IMU`; **actual Pi testing is currently deferred**.
Do not pipe reader JSONL from another host: its monotonic origin differs.

| Tool | Additional options / defaults |
|---|---|
| Sender | `--port 9874`, `--sensor-id imu`, `--reconnect-ms 1000` (10–60000), `--timeout-ms 500` (10–5000), `--help` |
| Observer | `--listen 127.0.0.1`, `--port 9874`, `--sensor-id imu`, `--visualiser-port 9870`, `--poll-ms 50` (10–1000), `--timeout-ms 500` (10–5000), `--stale-after-ms 200` (1–60000), `--help` |
| Replay | Required capture path, `--help`; real-time recorded schedule, no settings/serial/network writes |

Ports must be 1–65535. Sender timeout must exceed the chosen observer polling
interval plus scheduling allowance. SIGINT/SIGTERM stop socket processes;
network failure retries the same authenticated endpoint with current snapshots,
never plaintext. Invalid input stops the sender with failure. Protect logs;
tools do not print private keys or raw sensor data in network error messages.

## Tests and remaining gates

```bash
cmake -S hexapod-pi-bridge -B hexapod-pi-bridge/build -DCMAKE_BUILD_TYPE=Release
cmake --build hexapod-pi-bridge/build -j4
ctest --test-dir hexapod-pi-bridge/build --output-on-failure
ctest --test-dir hexapod-opengl-visualiser/build --output-on-failure
ctest --test-dir hexapod-server/build-tests -R '^(imu_physics|imu_shadow|imu_timing|imu_motion_shadow|physics_sim_bridge_frame_conversion|robot_runtime_physics_sim_corrections)$' --output-on-failure
```

Optional producer-to-C++ parser screen (visualiser built first):

```bash
HEXAPOD_IMU_VIZ_VALIDATOR="$PWD/hexapod-opengl-visualiser/build/test_imu_observation" \
  python3 hexapod-pi-bridge/tests/test_imu_observation.py
```

Host tests exercise real sender/observer processes, mutual TLS, exact pin,
wrong CA/missing cert/hostname, framing, nonce/version/order rejection,
zero/invalid/stale readings, epochs/restart/EOF, transit age and bounded input.
The visualiser tests cover independent state, producer compatibility, local
expiry without new messages, no-command observation and bounded panel layout.
Launcher tests cover actual replay/TLS/UDP, EOF, checksum preservation, early
SIGTERM cleanup and invalid input before launch. No physical device is opened.
The shadow tests cover source identity/immutability, body mounting, integration
without repeated-frame rejuvenation, stale/gap/epoch resets, invalid gravity,
and real mutual-TLS processes with blocked/broken stdout. Preview tests validate
new private JSONL output, EOF clearing and no-overwrite behavior.
Timing tests cover independent sampling at 120/200/240/480 Hz polling, seeded
noise, acquisition-clock validation, delayed expiry, dropped/reordered samples,
bounded queues and epoch flushes, plus explicit false-tilt/pre-expiry yaw misses.
Motion-candidate tests cover ideal auxiliary compensation, startup under
acceleration, tilted frames, prediction/withholding without duplicate integration,
source/time/epoch/rewrite rejection, assumed uncertainty/rate limits, unsupported
physical input and retained noise/false-auxiliary counterexamples.
Rendered panel inspection and a real graphical recorded-preview run were
completed on 2026-09-29; this is not full project/physics or physical qualification.

Remaining: physical Pi/USB/network/power tests (deferred), sustained load and
clock qualification, provisioning/supervised deployment, six-face/mounting and
heading checks, deliberate setting qualification, then separately designed
estimator consumers. See [IMU campaign](HARDWARE_IMU_CAMPAIGN.md). Control use
remains disabled irrespective of a recent/authenticated reading.
