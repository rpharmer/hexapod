# Sonar software completion

Started 2026-10-14. Preserve the existing dirty hardware campaign. No physical
capture, motor/relay command, service activation, commit or push in this batch.

## Scope and gates

- [x] Explicit acoustic-origin position and beam direction in server
  body coordinates (+X forward, +Y left, +Z up), validated and shared by physical
  telemetry and simulation. No guessed installed mount or automatic calibration.
- [x] Physics-scene ray query, separate from stepping/configuration commands,
  labelled simulated, observation-only, with missing/out-of-range returns null.
- [x] Visualiser diagnostic panel with source, freshness, range and mount;
  stale/absent observations must not retain a displayed valid range.
- [x] Separate opt-in Pi sonar service packaging, disabled by default, with
  credential checks, bounded individual measurements and graceful shutdown.
- [x] Reader/protocol, CLI/JSON, simulation geometry/IPC, visualiser and packaging
  tests pass. Existing motor/protocol behaviour unchanged.

MTF shadow comparison, physical mount qualification, sonar fusion/height-control
authority and powered testing are deferred. The simulator is an ideal geometric
beam model, not a claim of acoustic fidelity or calibrated HC-SR04 accuracy.

## Record

Initial tree: `bee95cd` plus preserved uncommitted hardware campaign. Existing
sonar diagnostic reader and server tests pass; there is no physics ray model,
visualiser sonar widget or persistent sonar service yet.

### Implementation checkpoint — 2026-10-14

All scoped code is now implemented:

- Paired server CLI acoustic-origin/axis settings, finite/bounded validation,
  normalisation and explicit diagnostic mount metadata. Physical mounts are
  never guessed; no calibration or body-height correction is applied.
- Optional versioned read-only physics UDP query, with unchanged existing
  configuration/state layouts. The server permits it only for the matching
  loopback physics runtime. It samples the current scene without advancing it.
  Nearest terrain/obstacle/leg returns are preserved; the own chassis is skipped.
- Control Room sonar section, physical/simulated provenance, range/age/health
  and mount. Missing/stale telemetry suppresses the valid-range display.
- Separate disabled-by-default service/env/firewall templates and opt-in
  continuous acquisition. Dedicated account, no USB devices, credential/wiring
  preflights, no restart loop, signal shutdown and bounded summary storage.

No Pi service installation/activation or hardware capture occurred. Existing
motor services, firmware, firewall and keys were not changed. The persistent
package still needs site provisioning and sensor-only hardware qualification
before enabling; `WIRING_REVIEWED=no` is deliberately fail-closed.
The MTF comparison remains deferred. No estimator, gait, height control or
source-fallback policy changes were made.

### Verification

Focused CTests: **23/23 passed** (Pi reader/protocol/confirmation/package 7,
server CLI/JSON/TLS/stream faults/actual physics telemetry 6, physics
geometry/sonar IPC/existing serve IPC/correction/IMU 6, visualiser parser/panel
and adjacent regressions 4). Server, physics simulator, visualiser and C++ reader
were rebuilt under WSL. `git diff --check` passed. The complete repository
verification and native Pi service activation were not run or claimed.

The tests explicitly cover mount offset and chassis tilt, bumped terrain,
nearest obstacle, leg occlusion, missing/below-plane returns, malformed query,
read-only pose preservation, source provenance, stale/null range, and simulator
disconnect. Panel rendering is tested with fresh, stale and missing data.
The first tilted-beam fixture incorrectly assumed an unobstructed floor; its
actual leg return led to separate clear-path and occlusion assertions, not a
runtime filter. A wide tilted geometry fixture needed a ground plane outside
the finite terrain patch; the test scene now models that explicitly.

[Machine-readable software checkpoint](testing-baselines/hardware/sonar-software-completion-report-2026-10-14-01.json).

### Server opt-in stationary-STAND height aid — 2026-10-14

Requested after the observation-only checkpoint above. Implemented as explicit
server CLI flags, off by default; no live activation. Mount and horizontal-ground
reference/return confirmation are mandatory. Physical source requires serial
runtime; simulated source requires matching loopback physics runtime.
One shared background observation reader serves both consumers.

The bounded estimator overlay requires stationary STAND, three agreeing raw/
fused contacts, fresh valid state/range, near-downward attitude, ≤50 mm height
innovation and three distinct consistent sonar samples. It affects only estimated
Z and its bounded correction velocity, never validity, bus health, contacts,
arming, requested height or a new IMU channel. Rejections fade the offset; mode
change cannot accept new aiding outside STAND. Invalid state/timing resets
aiding. Telemetry, replay and visualiser distinguish accepted versus fading
corrections. All guard values and frame assumptions are documented in the
[server README](../hexapod-server/README.md#experimental-sonar-height-aid-opt-in).

MTF comparison, walking-height fusion, physical mount/ground-return qualification
and all powered testing remain deferred. Source qualification is not upgraded
by a software flag. No Pi firmware/service/credential/firewall change or robot
command occurred in this batch.

Verification: server height-aid policy (35 checks), CLI validation, existing
runtime/freshness/fusion/JSON/replay, TLS polling/streaming/faults, default physics
observation and actual opt-in physics STAND integration pass. The end-to-end
test requires three distinct accepted readings and bounded correction, then
stops the simulator and requires stale/null sonar plus unaccepted aiding.
Visualiser parser and panel tests cover the opt-in labels as well.
No full repository verification or physical qualification is claimed.

[Opt-in verification and limits](testing-baselines/hardware/sonar-server-height-aid-report-2026-10-14-01.json).

### Walking height fusion software checkpoint — 2026-10-14

The previously deferred walking implementation is now a **separate experimental
opt-in**: `--sonar-walk-height-aid` requires the existing height-aid flag, explicit
mount, ground Z and ground-return confirmation. Default launches remain off;
the original flag alone stays STAND-only. Rigid proximal production physics,
gait, safety gates and requested height are unchanged.

Implemented:

- Bounded base-estimator pose/support history and conservative receipt-age
  acquisition interval, rather than assigning the delayed range to current
  attitude or inventing an acquisition timestamp. Physical acquisition adds a
  30 ms budget. Excessive temporal innovation span (>10 mm), motion, tilt,
  unsupported history or missing history rejects a sample.
- A separately cached innovation for each distinct range, so delayed readings
  do not freeze an old absolute body height during motion. Three distinct
  consistent samples remain mandatory. Brief handovers retain warmup only;
  they do not authorize stale ranges or unsupported poses.
- Conservative predicted-link beam veto, using calibrated geometry. With
  dummy commanded joint feedback this is not proof of physical clearance.
- Existing 25% measurement weight, 20 mm absolute correction bound and
  10 mm/s ramp/release. Bus health, validity, source qualification, X/Y/yaw,
  contacts, arming and timestamps are not promoted or renewed by sonar.
- WALK admission/history/temporal-span telemetry, replay and visualiser labels.
  Optional body-velocity JSON supports honest comparisons with the existing
  live average-speed gates; the binary motion protocol is unchanged.

Verification includes 28 walking policy checks, delayed moving-height and
20 mm biased-estimate fixtures, support loss/recovery, stale/faulted readings,
motion/attitude rejection, predicted-leg obstruction, defaults, identity and
5/10/20 ms cadences. Production server + rigid-proximal simulator off/on
comparisons cover TRIPOD, WAVE and reverse, with return to STAND. Each requires
real accepted WALK samples and the existing manifest locomotion gates, plus
no >3 mm height regression or >5% net-distance regression. No gates were loosened.

The unbiassed ideal-ray comparisons produce very small corrections (roughly
19–39 micrometres on the final rerun); these establish admission/non-regression, **not** physical
benefit. The biased delayed-motion unit fixture tests actual correction.
Baseline and aided net translation remain approximately 57–66% of integrated
governed command in this screen, below the separate 70% target. That locomotion
shortfall is recorded, not hidden by the existing live speed-band gate.

The initial SAFE_IDLE telemetry reports four startup fault samples in both
plants, then recovers before STAND; walking samples must remain healthy. A
control-mode/estimator snapshot can straddle the WALK entry epoch; the test
allows that diagnostic boundary only for the first 100 ms and still scores
the pose envelope over every WALK frame. Steady WALK diagnostics stay strict.

No hardware command, physical activation, Pi installation, firmware update,
service/key/firewall change or full repository verification occurred. Physical
mount/beam/ground-return and wireless timing qualification remain required;
the MTF shadow comparison remains deferred. Flat-ground walking does not imply
terrain reconstruction, sonar odometry or uneven-ground navigation.

Final focused regression run: **16/16 server CTests and 2/2 visualiser CTests
passed**, including all three actual off/on walking comparisons, STAND aiding,
TLS faults, runtime/freshness/fusion, CLI, JSON and replay. `git diff --check`
passed. The report retains all six final comparison records and source/gate
checksums for this dirty-tree checkpoint.

[Walking verification, comparison metrics and remaining work](testing-baselines/hardware/sonar-server-walking-height-report-2026-10-14-01.json).

Next acceptance work: sensor-only mounted motion/beam-clearance and timing
qualification, followed by explicitly supervised physical comparison when
authorized. Independently track the 70% net-translation shortfall. Neither item
is a reason to activate this feature by default or relax its support/age guards.
