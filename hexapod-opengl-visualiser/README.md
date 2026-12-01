# hexapod-opengl-visualiser

OpenGL + ImGui visualiser for live hexapod diagnostics.

The separate **Probabilistic fusion (observe only)** panel displays the new
`probabilistic_observation` telemetry field: height, initial-heading planar
velocity, approximate marginal standard deviations, freshness and worker health.
It accepts only the declared synthetic replay profile, rejects authority claims
and expires old values locally without comparing unrelated host clocks. This
panel neither renders an active fused robot pose nor grants control. The server
producer is default-off; ordinary launches do not start it. Use the server's
explicit `--probabilistic-observe-replay inputs.json` in sim mode, then open the
viewer with `--observe-only --probabilistic-panel` for a separate visible window.
The replay is independent of the displayed robot's motion.

For automated visual checking, `--capture-observation-frame new.ppm` keeps the
window hidden, captures its own rendered framebuffer once current velocity is
visible, then closes (8 s timeout). It requires `--observe-only`, refuses an
existing output path, and sends no command traffic. This is a display check,
not acquisition-time/uncertainty qualification.

The optional **Practical fusion (observe only)** panel accepts joint local
clearance/world-XY velocity telemetry with full covariance and exposure age.
Malformed, stale or authority-claiming payloads are not displayed as available;
an absent object clears the previous observation. This panel never selects an
estimator or grants motion authority. Parser controls are covered by the
`practical_observation` CTest. See the practical fusion delivery plan for the
candidate's software-only admission limits.

**Docs:** [`docs/VISUALISER.md`](../docs/VISUALISER.md) (overview) ·
[`docs/VISUALISER_COMMAND_CHANNEL.md`](../docs/VISUALISER_COMMAND_CHANNEL.md)
(command stream) ·
[`docs/VISUALISER_CONTROL_ROOM_CAMPAIGN.md`](../docs/VISUALISER_CONTROL_ROOM_CAMPAIGN.md)
(current control-UI issues and acceptance gates).

It can render either:

- `hexapod-physics-sim` scene preview (**binary** `MPV1` wire format: `viz.scene_clear`, `viz.entity_static`, `viz.entity_frame`, `viz.terrain_patch_meta` + `viz.terrain_floats` chunks; see `hexapod-common/include/minphys_viz_protocol.hpp`)
- `hexapod-server` telemetry packets (**JSON**: `geometry`, `joints`, nav/fusion summaries)
- separate observe-only physical IMU packets from the server-host sensor
  observer, shown under **Physical IMU (observe only)**. Raw sensor-frame
  readings and ages never replace robot pose or control telemetry. Recorded
  replay is labelled; stale/silent data expires independently. See the
  [sensor runbook](../docs/IMU_OBSERVATION_PROTOCOL.md) for the opt-in authenticated
  path and same-Linux-host loopback/shared-clock display requirement.
- and can send optional reverse **command** packets to the server (UDP JSON on port 9872; scenarios / nav / motion)

## Dependencies

- CMake 3.16+
- OpenGL 3.3 **core** profile (programmable pipeline; bundled GLAD loader in `third_party/glad/`)
- GLFW 3.3+

### Rendering notes

- Wireframe lines use the programmable pipeline; **line width** may appear as 1px on some drivers (OpenGL core profile does not guarantee wide lines).
- **MSAA** is enabled via `GLFW_SAMPLES=4` when supported.

## Build

Run from `hexapod-opengl-visualiser/`:

```bash
cd hexapod-opengl-visualiser
cmake -S . -B build
cmake --build build -j
```

## Run

Run from `hexapod-opengl-visualiser/`:

```bash
./build/hexapod-opengl-visualiser --udp-port 9870
```

Prefer the repo launcher (builds on demand and raises focus under WSLg):

```bash
# from repo root
./scripts/run_visualiser.sh -- --udp-port 9870
```

For sensor-only observation, use `--observe-only --imu-panel`. Observe-only
creates **no command socket**, including no automatic scenario-list query,
and disables scenario/navigation/motion submissions. `--imu-panel` opens the
separate, closable **Physical IMU (observe only)** window at startup. Reopen
it from the Control Room's IMU section; F1 only hides the Control Room, not
the independent sensor window. Existing command-enabled launches are unchanged.

A self-contained, hardware-free preview is available from repo root:

```bash
python3 scripts/preview_imu_recording.py /path/to/EXISTING-CAPTURE.jsonl
```

The launcher uses random loopback ports, temporary test credentials, no robot
server and no serial access. It preserves the usual saved UI layout by using
a temporary working directory. See the [preview runbook](../docs/IMU_OBSERVATION_PROTOCOL.md#one-command-local-recorded-preview)
for `--duration-s`, `--no-window`, `--render-dir`, cleanup and render QA.

Under WSL/WSLg the launchers prefer the **X11** GLFW backend and try to raise
the window via `scripts/raise_wslg_window.ps1`.

If the window title starts with **`[WARN:COPY MODE]`**, this is a WSLg
shared-memory failure (not a hexapod focus bug). Alt+Tab cannot show a usable
surface either. Diagnose with:

```bash
./scripts/check_wslg_gui.sh
```

Typical symptom in the system distro: `ls /mnt/shared_memory` → `Function not
implemented` while `weston.log` has `enable_copy_warning_title = 1`. See that
script’s workaround notes (WSL update, or external X server / `guiApplications=false`).

The renderer listens on UDP port `9870` by default.

For simulator scene packets:

```bash
cd <repo-root>/hexapod-physics-sim
cmake -S . -B build
cmake --build build -j
./build/hexapod-physics-sim --sink udp
```

For live robot telemetry:

```bash
cd <repo-root>/hexapod-server
./build/hexapod-server --telemetry-enable --telemetry-port 9870
```

Optional command channel (scenario, navigation and idle-motion controls from the overlay):

```bash
# server
./build/hexapod-server --telemetry-enable --command-enable \
  --command-port 9872 --command-scenarios-dir scenarios

# visualiser
./build/hexapod-opengl-visualiser --udp-port 9870 --command-port 9872
```

Protocol: [`docs/VISUALISER_COMMAND_CHANNEL.md`](../docs/VISUALISER_COMMAND_CHANNEL.md).

In the visualiser:

- `F1` toggles the overlay panel
- the bounded **Control Room** keeps Stop scenario and Cancel navigation at
  the top, with sections for view, commands and observation. Idle motion has
  explicit Walk (TRIPOD) and Stand & hold actions; Stand & hold is not an
  emergency stop. Results are tracked by request reference as pending,
  applied, rejected or timed out without pausing the render loop
- telemetry and command-reply ages are shown separately; stale authority is
  unknown, and missing foot/contact measurements show `n/a`
- when physics scene entities are present, the measured scene is shown by default and the
  commanded telemetry robot is hidden to avoid servo-lag double images
- the Control Room names the active robot view and offers **Show command
  wireframe too** when the measured scene has hidden the command model; the
  same setting is under View and camera as `Overlay command on measured scene`
- if the visualiser joins an already-running simulator, shape descriptions are
  refreshed every 30 preview frames; pose-only entities no longer hide the
  command-wireframe fallback while the viewer waits for those descriptions
- the command wireframe uses the server's calibrated servo geometry; when a
  terrain patch is available, its local ground grid replaces the overlapping
  blue plane grid (the blue plane remains the fallback without terrain data)
- a visual-only 10 cm green ground reference extends around the moving robot;
  it is not additional collision terrain or navigable-map evidence
- click-to-goal uses logical window coordinates on scaled displays and the
  displayed ground height. A successful command reply means navigation was
  accepted, not that the goal was reached; check the lifecycle shown above
  the controls

## Optical-flow observation display

Control Room's **Optical flow / velocity aid** section displays physical MTF-02P
or explicitly simulated provenance, protocol, separately fresh range and flow,
raw X/Y, quality, receipt-age bound and unqualified sensor-frame velocity
candidate when available. MSP motion has unverified units and no candidate.
The raw candidate is not gyro corrected and observes no vertical velocity.
When the server's separate experimental velocity opt-in is present, the panel
also shows shadow/aid, acceptance/rejection/fading reason, compensated world
X/Y correction, independent gyro provenance and temporal uncertainty. Its
covariance is explicitly conditional and unqualified, not full-state accuracy.
The **Estimate evidence / limits** section distinguishes simulated measured
position/velocity/heading from contact-plane and commanded-joint proxies.
Neither panel provides a fusion-enable command or physical arming control.

The separate **Body IMU / relative odometry shadow** foldout reports the native
HXI2 sensor link, authenticated-peer report, recorded provenance, mapped body
gyro, relative attitude and optional local X/Y position segment. Gyro values
expire at their 50 ms bound; stale/missing/malformed data is suppressed. Shadow
positions never move a rendered robot, supply navigation or change commands.
Segments reset at gaps/rejections; they are not a continuous trajectory.
The older **Physical IMU (observe only)** window remains for the legacy Python
diagnostic packets; the two wire protocols are deliberately different.
Missing/malformed packets clear values; silent/stale telemetry suppresses them
at 200 ms. The panel does not enable a source or command the robot.

## Sonar observation display

The Control Room has a **Sonar (observe only)** section for server telemetry.
It shows physical versus **SIMULATED** provenance, sensor status, beam distance,
conservative receipt-age bound and optional acoustic-origin/beam-axis settings
in the body forward/left/up frame. The panel adds no command. When the server's
experimental height-aid opt-in is present, it explicitly shows enabled,
accepted/rejected/fading status, reason and correction; it no longer claims that
those readings are unused for height. Observation-only remains the default.
The separate walking opt-in is labelled STAND + guarded WALK, with its current
profile and temporal innovation span. This display does not activate aiding.
Missing/malformed packets clear the displayed observation; late or silent
telemetry suppresses the range at the existing 300 ms freshness bound.
A beam return can be a leg or other obstruction, not necessarily the floor.

## Practical fusion observation display

The **Practical fusion (observe only)** foldout distinguishes the legacy scalar
height, world-XY joint CI, and new `local_heading_exposure_bound` variants.
The latter is an exposure-fit velocity in a level frame aligned with the body
heading at exposure midpoint. It is **not** global/world velocity or a predicted
current velocity. It shows original exposure/reference time, separate publisher
fast/range ages and height/velocity cross covariance. No new command is added.

Timestamp fields are strict 64-bit integers; malformed/mixed frames, invalid
covariance, stale evidence or authority claims cannot appear available.
Missing packets/fields clear the observation. Silent streams also time out the
display using local elapsed time plus the published age. Network transit is
unqualified: clocks on different hosts are not subtracted. These display
checks are not a sensor-freshness or control qualification.

This producer remains test-local and absent on normal server launch. The new
software held-out comparison passed point accuracy, marginal coverage and
continuous backend observation availability, but failed heavy-tail joint
coverage. The panel must not imply full uncertainty or robot-driving admission.

## Conditional interval observer display

The separate **Interval observer (observe only)** foldout displays the optional
server `native_set_observation` fragment. It shows range-time height,
analysis-time height/vertical-speed marginal intervals and whole-exposure mean
planar velocity separately. These are conditional model bounds, **not point
estimates, Gaussian covariance or calibrated 95% confidence**. The frame is a
reviewed local gravity-aligned frame, not body heading or global/world axes.
No robot rendering, navigation, command or active control estimate is changed.

The parser validates original complete `joints` packet bytes with bounded
size/depth/work, rejects duplicate root/nested keys and quoted/nested key
lookalikes, then applies the strict versioned observation validator. Malformed
or absent metadata clears the display. Duplicates/older same-context packets
cannot renew local receipt time; same-tick fault withdrawals still clear data.
Each output has its own display TTL derived from its sender-time age and local
wait. Sender timestamps are never replaced with viewer uptime. This is display
policy, **not authenticated replay protection or network-transit qualification**.

The normal server selects no producer by default. Only explicit API diagnostics
injection currently supplies this field; unknown/native models start no worker.
The profile-8 software component's frozen qualification is recorded separately
from this display; no physical/native uncertainty or control admission follows.

Strict decoding uses the same pinned header-only **nlohmann/json v3.11.3** as
the server tests (a suitable installed CMake package can satisfy it). Standard
CMake configuration fetches it when needed. An existing local source checkout
can be supplied through `FETCHCONTENT_SOURCE_DIR_NLOHMANN_JSON` for an offline
build. It does not change the visualiser's C++17 requirement. From repo root:

```bash
cmake -S hexapod-opengl-visualiser -B hexapod-opengl-visualiser/build
cmake --build hexapod-opengl-visualiser/build -j2
ctest --test-dir hexapod-opengl-visualiser/build --output-on-failure
```

`test_native_set_observation_view` covers strict original-byte parsing, separate
expiry, source/epoch semantics, deterministic input mutation and headless ImGui
fresh/expired/invalid/missing-model rendering. The actual server UDP-to-this-
parser test is `native_set_observation_telemetry` in the server tests.
