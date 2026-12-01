# Optical-flow integration campaign

## Scope — 2026-10-14

Implement the MTF-02P observation path across Pi, server, simulation and visualiser.
Preserve rigid proximal physics and the separate sonar height-aid opt-in.
No hardware activation, robot command, firmware, service, firewall or key changes
are authorized by this software batch.

## Batches

1. Shared versioned observation protocol, independent range/flow identity and age,
   bounded C++ Micolink/MSP decoder, read-only C++ UART/TLS producer.
2. Background authenticated streaming server observer, explicit source selection,
   observation telemetry only; no estimator or actuator linkage.
3. Read-only physics extension with declared sensor axes/offset, nearest surface
   range, translational/rotational apparent flow and invalid-height handling.
4. Visualiser provenance, range, raw flow, quality, candidate velocity and freshness.
5. Decoder/protocol/TLS/fault/physics/telemetry/UI tests and reproducible checkpoint.

Velocity fusion is a later separate opt-in batch: measured mounting/signs,
gyro/lever-arm compensation, trusted height scaling, timing and uncertainty,
source rejection/recovery, identical-input comparisons and supervised hardware
qualification are required first. Neither raw quality nor a software flag
qualifies the sensor.

## Contracts and unresolved physics

Micolink units and scaling follow [MicoAir's decoder reference](https://micoair.com/docs/decoding-micolink-messages-from-mtf-01/):
cm/s at one metre, scaled by height in metres. This is only an unqualified
sensor-frame candidate. MSP motion retains raw integer units; no conversion
is invented. Module status codes and axis signs remain unverified.

Range and flow packets have separate sequences and age bounds. Range-only traffic
cannot keep old flow fresh, and vice versa. Network receipt is not the sensor's
acquisition time. Source restarts require a new explicit connection; malformed,
stale or disconnected observations never become healthy robot state.

The first virtual model uses a declared sensor basis and central ray on static
surfaces; it includes sensor lever-arm velocity and apparent rotational flow.
It does not model texture, exposure, lighting, optical calibration, real MSP
units, gyro correction or TOF material bias. Returns from legs/obstacles are
not relabelled ground. All values remain unqualified observations.

## Acceptance

- Default source disabled; no estimator/control authority.
- Bounded parsing, checksum/CRC/version/identity validation.
- Distinct range and flow expiry; no duplicate freshness renewal.
- TLS peer authentication, finite freshness fence, no network wait on control.
- Read-only simulation query never steps physics or updates targets.
- Static/translation/rotation/lever-arm/occlusion and missing-range tests.
- Actual server telemetry and visualiser missing/stale/malformed tests.
- Existing sonar paths remain green.
- Full physical qualification and opt-in velocity fusion remain deferred.

## Progress

### Observation implementation checkpoint — 2026-10-14

Batches1–5 are implemented, off by default:

- Shared HXF1 fixed-size/versioned observations with distinct range/flow IDs
  and age bounds, opaque device time, raw quality/status, two-axis values and
  honest physical/simulated provenance. No vertical velocity is invented.
- C++ `hexapod-mtf02p` receive-only UART + mutual-TLS producer; dry-run default,
  explicit reviewed device/protocol, bounded duration, cooperative port lock,
  signal shutdown and explicit continuous option. No motor linkage.
- Background server streaming worker and explicit physical/simulation CLI;
  telemetry only. Stale/null/fault/identity rejection cannot renew robot validity.
  Physical MSP remains raw; Micolink height scaling remains a candidate.
- Read-only simulated mount/ray/translation/rotation/lever-arm model, up to6 m.
  Unmodelled dynamic obstruction sets virtual flow_status255 and quality0
  while preserving its range, rather than assuming stationary ground.
- Control Room optical-flow panel with independent range/flow expiry, quality,
  raw units and candidate. Missing/malformed/silent packets suppress values.
- One reusable bounded TLS service implementation for sonar and flow, preserving
  sonar's100 ms publish schedule and flow's20 ms schedule. No hidden queue,
  fallback, reconnect, protocol relaxation or sensor-control promotion.

The first broader test run caught a duplicate sonar reader introduced by an
incorrectly attached else branch in publisher wiring. The added flow branch
now follows the intact sonar if/else. The diagnostic source serves one client;
the old fault test therefore detects recurrence. It passed three consecutive
runs after the fix, without changing connection or freshness thresholds.
Failure diagnostics now retain source progress and server stderr.

Focused verification: **49 CTests passed** across server21, Pi software16,
physics8 and visualiser4. This includes the unchanged sonar STAND/WALK off/on
screens, TLS peer authentication, version/nonce faults, fragmentation/coalescing,
duplicate age, delayed/unknown fences, independent channel expiry, real C++
UART reader via PTYs for both protocols, actual simulator-to-server telemetry,
and read-only world preservation. The new decoder/protocol unit has42 checks.
Three repeated PTY runs and three repeated sonar fault runs also passed.
The full repository verification and native Pi qualification were not run.

One pre-existing cross-component include resolution problem surfaced during
the physics build: control_config referenced the sonar aid through the server's
private sensor include search path. It now uses its public sensors/ path; the
gravity-feedforward model-consistency target builds and passes.

No hardware commands, SSH activation, firmware, live services, firewall or key
changes occurred. The new observer is not wired into production fusion or
navigation. Existing captures/readers remain supported; there is no automatic
service deployment. [Usage](../hexapod-server/README.md#optical-flow-observation-opt-in)
and [Pi producer](../hexapod-pi-bridge/README.md#mtf-02p-authenticated-observation-producer)
describe explicit launches.

[Machine-readable checkpoint](testing-baselines/hardware/optical-flow-observation-report-2026-10-14-01.json).

### Next batch: shadow motion qualification before opt-in fusion

1. Qualify sensor X/Y signs and mounting rotation/lever arm with controlled
   translations and rotations; do not infer them solely from cable/lens layout.
2. Confirm physical output units/status and quality semantics. MSP conversion
   remains blocked until documented and verified.
3. Choose independently qualified height for scale and its uncertainty; the
   MTF TOF bias/material dependence cannot silently become velocity truth.
   Keep the deferred MTF/sonar comparison separate and explicitly scheduled.
4. Add synchronized gyro/flow timing, rotational compensation and declared
   uncertainty to a replay/shadow candidate. Receipt age is not exact
   acquisition time; no fresh-age reset on resampling.
5. Test translation, yaw/tilt, stationary drift, texture/lighting/occlusion,
   gaps/restarts and wrong signs against identical simulated inputs first.
   Only then add a separately explicit opt-in planar fusion path, bounded
   correction/rejection and unchanged safety/locomotion gates.

At this checkpoint, do not promote candidates to body velocity, claim
odometry, enable navigation on them or enable this source by default.

### Follow-up — experimental velocity fusion, 2026-10-14

The software replay/shadow and separately opted-in physics velocity aid now
exist. The original observation report above is a historical checkpoint;
observation by itself still has no control authority and defaults stay off.
One shared background observer feeds both telemetry and optional aiding.
Rotation, lever arm, ground-plane scale, delayed history, distinct sample
updates, bounded corrections and conditional uncertainty are implemented.
Physical aiding is explicitly blocked pending authenticated mapped body IMU
ingress, physical sign/scale/timing qualification and wider attitude/odometry
work. The synthetic contact-plane IMU is excluded from de-rotation.
See [the state-estimation campaign](STATE_ESTIMATION_FUSION_CAMPAIGN.md) for
verification and remaining work; no physical deployment occurred.
