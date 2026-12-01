# hexapod-physics-sim

## Offline native-fusion dynamics inventory (W0/W1)

`export_native_dynamics` is a test/development executable, not a serve mode.
It reuses the production scene and Pinocchio tree through existing APIs. It
does not step the simulation, solve contacts, operate hardware or invoke fusion.

From repository root, with Pinocchio-enabled tests configured:

```bash
source scripts/lib/pinocchio_env.sh
cmake --build hexapod-physics-sim/build --target export_native_dynamics -j2
hexapod-physics-sim/build/export_native_dynamics --development-only
hexapod-physics-sim/build/export_native_dynamics --development-only --grounded-rest
```

JSON includes the nominal 25/24 configuration/tangent dimensions, rest state,
inverse mass from ABA response, independently checked dense dynamics, wire/body
bindings, masses/inertias, motor limits and contact-point/world Jacobians.
The frame is sim Y-up; the established reflected polar-vector conversion is
recorded. Angular vectors require the axial sign det(C); see the paired source.
The spawn candidate's feet have a 3 mm gap. `--grounded-rest` explicitly
translates this candidate down to its plane; it is not a measured robot pose or
the E36 startup trajectory. The actuator model is nominal 6 V, not a physical
supply calibration. Unset Pinocchio/servo experiment overrides before export;
the tool rejects them. Actual joint-position limits are not supplied by this
scene export, and missing joint history remains unknown.

CTests `native_dynamics_model_export` and `native_dynamics_schema_roundtrip`
check the production API export and ten malformed model/binding cases. The
optional HiGHS candidate checker is documented in the server README. A failed
candidate solve never proves physical impossibility.

### Articulated time-window capture (W2)

The separate test executable records complete simulated q/v transitions, the
18 requested targets, applied generalized torques, nominal motor limits,
detected plane-contact identities/points/normals/Jacobians, inverse mass,
energy/work and solver status. It never connects to a server or hardware.

From repository root:

```bash
source scripts/lib/pinocchio_env.sh
cmake --build hexapod-physics-sim/build --target capture_native_dynamics_window -j2
hexapod-physics-sim/build/capture_native_dynamics_window \
  --development-only --scenario joint-motion --steps 200 --dt-us 2000
ctest --test-dir hexapod-physics-sim/build -R native_dynamics_window_roundtrip --output-on-failure
```

Scenarios are `freefall`, `stand`, a small sinusoidal single-joint command
(`joint-motion`), and `tripod-stroke`. The latter smoothly raises {0,3,4}
using the actual tree's initial point Jacobians and gives the other three legs
a small stroke. It is a test-local moving-support experiment, not production
IK or a walking gait. Schema 2 adds detected per-leg counts and normal impulses;
planned support never substitutes for measured/detected contact.
Capture is bounded to 1,000 steps at
1–10 ms; freefall is limited to 100 ms. These are nominal 6 V model experiments,
not the real supply. Experiment environment overrides reject. Output is JSONL:
one versioned header, every transition, then a mandatory completion ledger;
an interrupted capture cannot be accepted as a complete window.

A lockstep twin runs without the intervening matrix/Jacobian/energy audits
and must agree within 1e-12. The completed nine-window development campaign
has exact twin agreement. Raw contacts and last servo-balance data remain
labelled: retries cannot be reconstructed from a single last-substep torque,
and unsupported/unmapped contacts are not silently treated as absent.

The checker in the server tools verifies an independent SE(3) exponential,
continuity, dense/ABA and affine dynamics, torque-speed limits, energy/work
ledgers and link speed guards. Optional NumPy impulse reconstruction searches
a numerical cone-compatible allocation; failure is unresolved, never an
exclusion certificate. It does not prove nonlinear complementarity or
continuous physical feasibility. Simulated q/v are not encoder measurements;
physical initial joint bounds and model discrepancy remain unknown. Sensor
constraints are not joined by the mechanical checker itself.

For the separate, **unadmitted** point/boxcar sensor pairing study, see
`pair_native_dynamics_packets.py` and `check_native_paired_source.py` in the
server tools and campaign §12. The native replay rejects its distinct schema.
The diagnostic `retries` field is cumulative: the window checker uses its
per-transition delta, not a nonzero lifetime count, to identify retry steps.
The true internal retry histories are still unavailable and cannot be
replaced by a full-step torque/pose guess.

## Optional ideal optical-flow observations

Read-only UDP extension types8/9 (`optical_flow_sim_protocol.hpp`) sample a
declared sensor origin and orthonormal X/Y body axes. Z is their cross product.
This neither steps the world nor changes configuration, joints or assimilation;
existing motion packet layouts and revision remain unchanged.

The ideal central ray returns nearest terrain/static obstacle distance up to
6 m. Flow uses sensor-point linear velocity plus apparent rotational image
motion, projected into the declared sensor axes and quantized to the virtual
cm/s-at-one-metre convention. Below80 mm, above6 m or on an independently
dynamic obstruction, quality is zero and no velocity candidate is produced.
Dynamic obstruction range remains visible; virtual flow_status255 means its
surface motion is unmodelled. It is not a physical MicoAir status interpretation.

Texture, illumination, exposure, real optical calibration/FOV averaging,
TOF surface bias and gyro compensation are not modelled. This is explicitly
simulated, unqualified sensor evidence—not raw COM truth pretending to be a
physical measurement. The server source is opt-in and observation-only.
See [launch flags](../hexapod-server/README.md#optical-flow-observation-opt-in)
and the [campaign](../docs/OPTICAL_FLOW_INTEGRATION_CAMPAIGN.md).

Headless 3D rigid-body physics engine (**minphys3d**) plus a small **demo driver** (`hexapod-physics-sim`) used to simulate stacks, joints, compound shapes, and a hexapod-style articulated scene. The same engine is linked into many focused unit/regression tests.

This crate is intentionally lightweight: no rendering inside the simulator. Optional **UDP** output streams pose updates to external tools (for example the sibling [`hexapod-opengl-visualiser`](../hexapod-opengl-visualiser) project).

## Contents

Serve-mode physics protocol revision **2** adds interval-averaged chassis linear
and angular acceleration plus actual world gravity for the server's ideal IMU.
Measurements use velocity changes over a completed simulated `StepCommand`,
including contact impulses, not wall/network time. External state corrections
are outside the measured interval. Snapshots and partial/held steps mark the
kinematics unavailable, never fresh gravity-only stand-ins. Server and simulator
must be rebuilt together; both handshake directions reject old revisions.
The sensor is at chassis COM by default; tested offset, frame and specific-force
equations are in [reference frames](../docs/REFERENCE_FRAMES.md#33-server-worldbody-velocity-conversion).
This does not add physical IMU input, noise/bias/delay, or change the solver default.

| Piece | Role |
|--------|------|
| `include/minphys3d/` | Public headers: world, bodies, joints, collision, solver types |
| `src/core/` | World integration, broadphase, narrowphase dispatch, contact pipeline, constraint solver |
| `src/narrowphase/` | GJK / EPA helpers |
| `src/solver/` | Block solvers and island ordering |
| `src/demo/` | CLI demo, JSON scene loader, frame sinks, interactive terminal |
| `tests/` | `CTest`-registered executables (math, GJK, cylinders, servos, scenes, …) |
| `assets/scenes/examples/` | Example **minphys** JSON scenes (`schema_version` 1 or 2) |

## SpeedLimit retry damping

Explicit-actuator SpeedLimit retries reduce proportional position demand to
the existing 0.5 scale while retaining full damping. Healthy steps, NCP
retries, implicit-actuator experiments and the torque-speed envelope are
unchanged. `HEXAPOD_PINOCCHIO_RETRY_KEEP_DAMPING=0` restores the historical
half-damping retry for diagnostics. Accepted history records proportional and
damping scales separately. `test_servo_pd_request` exercises the braking law.

Contact-frame warm-start transport is a separate, **default-off** experiment
(`HEXAPOD_PINOCCHIO_TRANSPORT_WARM_START=1`), despite its passing mathematical
unit test `test_contact_warm_start`: it regressed the moving-balance probe.
See [walking campaign §3.24](../docs/SEQUENTIAL_WALK_DISTANCE_LEFTOVERS.md)
for live evidence and rejected alternatives. Mode 1 and existing safety and
contact-recovery policies are otherwise unchanged.

## Slow-liftoff actuator balance probe

From the repository root, in a clean shell without `HEXAPOD_*` experiment
overrides:

```bash
source scripts/lib/pinocchio_env.sh
cmake --build hexapod-physics-sim/build --target test_pinocchio_liftoff_probe -j1
hexapod-physics-sim/build/test_pinocchio_liftoff_probe
hexapod-physics-sim/build/test_pinocchio_liftoff_probe --gravity-bias
hexapod-physics-sim/build/test_pinocchio_liftoff_probe --gravity-bias-from-lift
hexapod-physics-sim/build/test_pinocchio_liftoff_probe --server-self-weight
hexapod-physics-sim/build/test_pinocchio_liftoff_probe --server-actuator-stiffness
hexapod-physics-sim/build/test_pinocchio_liftoff_probe --moving-balance
hexapod-physics-sim/build/test_pinocchio_liftoff_probe --moving-gravity
hexapod-physics-sim/build/test_pinocchio_liftoff_probe --moving-lead
ctest --test-dir hexapod-physics-sim/build -R '^test_pinocchio_liftoff_' --output-on-failure
```

The constructed-pose probe lifts one leg over one second, comparing free and
pedestal-supported chassis for legs 2 and 5. JSON reports physical-sphere height,
actual PD torque/stiffness, an independent potential-energy gravity check and
settled joint balance. `--gravity-bias` adds selected-leg self-weight compensation
after liftoff; `--gravity-bias-from-lift` applies it from lift onset. Both are
test-local target offsets, not simulator modes or default controller changes.
The normal torque envelope and safety guards remain active. The default probe
uses explicit damping; do not enable the implicit-damping experiment for these
explicit motor-law reconstruction tests.

`--server-self-weight` instead uses the server's analytical stiffness proxy and
existing angle clamps, on the same post-liftoff 250 ms ramp. It isolates the
angle conversion (no live IMU gating/LPF), not the entire walking controller.
`--server-actuator-stiffness` uses the same helper, ramp and angle limits with
the explicit sampled actuator gains instead of the point-mass proxy. The
`test_pinocchio_liftoff_actuator_stiffness` CTest also verifies reported gains
against healthy-step torque reconstruction. It does not relax gait gates.
JSON includes full 3D command error and proxy/actual stiffness. No acceptance
claim follows from a small vertical error alone. The separate
`test_pinocchio_server_gravity` target independently checks server holding
torques against the actual Pinocchio model's potential-energy gradient.
See [campaign §3.21](../docs/SEQUENTIAL_WALK_DISTANCE_LEFTOVERS.md#321-gravity-model-corrections-rejected-walking-screen-and-stiffness-contract).

Save the three outputs as `baseline.jsonl`, `gravity-bias.jsonl` and
`gravity-onset.jsonl` in a fresh directory. Then retain a report (never overwrites):
`python3 tools/report_liftoff_balance.py RUN_DIR NEW_REPORT.json`.
See [campaign §3.20](../docs/SEQUENTIAL_WALK_DISTANCE_LEFTOVERS.md#320-supported-leg-torque-balance-finite-pd-self-weight-sag).

The three `--moving-*` modes use a 250 ms lift and audit the first 400 ms,
separating loaded/unloaded gravity, damping, inertia, Coriolis, inferred contact
and saturation contributions. `--moving-gravity` adds oracle gravity from lift
onset; `--moving-lead` also adds `Kd/Kp` times reference rate. These oracle
offsets are **not** capped by the server's gravity-angle bound. Full physical
torque/speed guards remain active. Contact torque is inferred from balance,
not independently measured, and absolute contributions can cancel in sign.
Save outputs as `baseline.jsonl`, `gravity.jsonl`, `lead.jsonl` in a new folder;
use `python3 tools/report_liftoff_balance.py RUN_DIR NEW_REPORT.json --moving`.
Better isolated lifting did not qualify either live lead candidate; see
[campaign §3.23](../docs/SEQUENTIAL_WALK_DISTANCE_LEFTOVERS.md#323-moving-damping-balance-rejected-velocity-lead-final-target-rate-repair).

## Requirements

- **CMake** 3.16 or newer  
- **C++17** compiler (GCC, Clang, or MSVC)  
- **POSIX**-style OS for the **UDP** sink (Linux, macOS, WSL). On native **Windows**, `--sink udp` falls back to a dummy sink (see `src/demo/frame_sink.cpp`).
- **Pinocchio 4.1.x** for the whole-body solver on Linux. From the repository root,
  run `scripts/setup_pinocchio.sh`. Supported Ubuntu LTS releases use robotpkg in
  `/opt/openrobots`; newer WSL releases use the official `pin` wheel in `.deps/`.
  Dependency paths are scoped to project scripts and do not modify the shell profile.

## Configure and build

Run from `hexapod-physics-sim/`:

```bash
cmake -S . -B build
cmake --build build -j
```

### CMake options

| Option | Default | Meaning |
|--------|---------|---------|
| `MINPHYS3D_BUILD_DEMO` | `ON` | Build `hexapod-physics-sim` |
| `MINPHYS3D_BUILD_TESTS` | `ON` | Build tests and register them with CTest |
| `MINPHYS3D_ENABLE_PINOCCHIO` | `ON` on Linux, `OFF` elsewhere | Build the Pinocchio 4.1 whole-body solver; set `OFF` for legacy-only diagnostics |

Examples:

Run from `hexapod-physics-sim/`:

```bash
cmake -S . -B build -DMINPHYS3D_BUILD_DEMO=OFF
cmake -S . -B build -DMINPHYS3D_BUILD_TESTS=OFF
```

The static library **`minphys3d_core`** holds all shared engine sources; the demo and each test executable link it once.
Release and RelWithDebInfo builds also optimize the Pinocchio adapter itself;
Debug keeps that template-heavy translation unit at `-O0` to limit build memory.

## Running the demo

Executable: `build/hexapod-physics-sim` (run from the build tree or pass paths accordingly).

### Command-line interface

| Flag | Description |
|------|-------------|
| `--sink dummy\|udp` | Output: no network (`dummy`) or UDP packets to `--udp-host` / `--udp-port` (`udp`) |
| `--model default\|hexapod` | Built-in scene when **not** using `--scene-file` |
| `--scene-file PATH` | Load a **minphys** JSON scene (supported `schema_version`: **1** or **2**) |
| `--solver-iterations N` | Solver iterations per physics step in demo mode (default benchmark value from build) |
| `--serve` | **UDP physics server** (`hexapod-server` IPC): binary `ConfigCommand` / `StepCommand` → `ConfigAck` / `StateResponse` (listen **9871**, `--serve-port`). Add **`--sink udp`** to also emit minphys **scene JSON** each stepped frame to `--udp-host`:**`--udp-port`** for [`hexapod-opengl-visualiser`](../hexapod-opengl-visualiser) (same wire as the demo). |
| `--serve-preview-stride N` | In serve mode with UDP preview enabled, emit preview packets every N physics steps (default `1`) |
| `--resource-monitoring full\|top-level\|off` | Resource section detail for serve mode. `full` keeps the existing detailed per-section instrumentation, `top-level` keeps only coarse serve/world sections, and `off` disables section breakdowns while still logging top-level process CPU/RSS/VMS snapshots. |
| `--udp-host HOST` | UDP destination (default `127.0.0.1`) |
| `--udp-port PORT` | UDP destination port (default `9870`) |
| `--frames N` | Number of simulation frames (default `1200`) |
| `--realtime` | Pace the loop near ~60 Hz (useful when driving a live viewer) |
| `--zero-gravity` | Use zero gravity instead of `(0, -9.81, 0)` |
| `--interactive`, `-i` | Terminal REPL (configure sink/host/scene, then run) |
| `--autonext` | With `-i`, after each run load the next catalog preset automatically |
| `--autonext-run` | With `-i`, same as `--autonext` and also start the next preset run automatically |
| `-h`, `--help` | Print usage |

### Interactive mode (`-i`)

Inside the REPL, `presets` (or `catalog` / `scenarios`) prints a **large catalog** of curated `preset <name>` entries for UDP visual debugging: built-in classic/hexapod, the original `assets/scenes/examples/*.json` demos, and **38** additional scenes under `assets/scenes/visual/` (`vis_*.json`: collisions, joints, cylinders, half-cylinders, sleep-friendly stacks, and more). Most rows expose several **pipe-separated aliases** (for example `vis-hc-cyl|col-hc-cyl`). Each preset turns on **UDP** to `127.0.0.1:9870`, **Earth gravity** (unless the preset is zero-G), and **realtime pacing** by default (except `classic-soak`, which is CPU-fast for long regression-style runs).

Built-in demos:

Run from repo root:

```bash
./build/hexapod-physics-sim --sink dummy --model default
./build/hexapod-physics-sim --sink dummy --model hexapod --frames 600
```

JSON-driven run (paths relative to your cwd):

Run from repo root:

```bash
./build/hexapod-physics-sim --sink dummy --scene-file ../hexapod-physics-sim/assets/scenes/examples/stack_minimal.json
```

### UDP and OpenGL viewer

On Linux/WSL/macOS, UDP preview uses a **little-endian binary** protocol (`minphys_viz_protocol.hpp` in `hexapod-common`): wire magic **`MPV1`**, message kinds `scene_clear`, `entity_static`, `entity_frame`, `terrain_patch_meta`, and chunked `terrain_patch_floats` (large height grids are split across multiple datagrams under the IPv4 UDP size limit). See [`hexapod-opengl-visualiser`](../hexapod-opengl-visualiser/README.md) for the receiver. **Robot telemetry** to the same UDP port remains **JSON** (`geometry`, `joints`, etc.).

The terrain patch keeps a **bilinear belief surface** (`heights`) for LiDAR raycasts while optional **conservative collision** tops raise static colliders toward a 3×3 neighbourhood maximum; when enabled, the binary stream sets a flag for a third float layer (collision heights), which the viewer maps to `schema_version` **2** for drawing. Scene JSON `terrain_patch` accepts optional flags: `use_sample_binning`, `sample_bin_size_m`, `use_conservative_collision`, `scroll_world_fixed`, `lidar_fusion_enable`, `lidar_sample_stride`, `lidar_sample_weight`, `lidar_min_surface_confidence`, `lidar_contact_arbitration_radius_m`, `lidar_contact_disagreement_m` (see `TerrainPatchConfig` in `src/demo/terrain_patch.hpp`). LiDAR fusion runs after a response is generated, so it affects subsequent contacts/rays; low-confidence surface hits and hits that disagree with nearby stance-foot contact are gated. Implementation notes (DDA raycast vs stepped boxes) are in the header comment above `TerrainPatch`.

Typical two-terminal workflow:

```bash
# Terminal A — viewer listens
cd <repo-root>/hexapod-opengl-visualiser
./build/hexapod-opengl-visualiser --udp-port 9870

# Terminal B — sim sends to localhost
cd <repo-root>/hexapod-physics-sim
./build/hexapod-physics-sim --sink udp --realtime --model hexapod
```

Serve-mode examples:

Run from repo root:

```bash
# Default detailed instrumentation
./build/hexapod-physics-sim --serve --serve-port 9871 --resource-monitoring full

# Coarse thread-level comparison without nested section noise
./build/hexapod-physics-sim --serve --serve-port 9871 --resource-monitoring top-level

# Process-only CPU/RSS/VMS snapshots
./build/hexapod-physics-sim --serve --serve-port 9871 --resource-monitoring off
```

### Run log

Each demo run writes a text log when the `logs/` directory can be created next to the working directory (see `BuildDebugLogPath()` in `src/demo/scenes.cpp` / `scene_json.cpp`):

- Preferred: `logs/latest.log` (or `hexapod-physics-sim/logs/latest.log` when cwd is the repo root)
- Fallback: `hexapod-physics-sim.log` in the current directory if directory creation fails
- The demo, JSON-scene, and serve-mode loops also emit periodic `[resource] process_resource=...` snapshots with CPU and RSS/VMS data so you can compare deployment headroom across runs.
- In serve mode, `--resource-monitoring full|top-level|off` controls whether those snapshots also include detailed section totals, only coarse top-level sections, or process-only stats.

## Scene JSON (minphys)

- **`schema_version`**: must be **1** or **2** (values above **2** are rejected by the loader).  
- Example files live under **`assets/scenes/examples/`** (`stack_minimal.json`, `compound_preview.json`, `joints_distance.json`, …). Extra **visual-debug** scenes for the interactive `preset` catalog live under **`assets/scenes/visual/`** (`vis_*.json`).  
- The loader is implemented in `src/demo/scene_json.cpp`; it accepts the fields used there (bodies, shapes, materials, joints, solver iteration count, etc.).  
- Example JSON may contain `//` comments for human readers; strict JSON-only tools should strip those before parsing outside this project.

Supported **primitive** shape types include sphere, box, plane, capsule, cylinder, and half-cylinder; **compound** aggregates child primitives with local transforms (see `IsCompoundChildShapeSupported` in the headers for allowed child shapes).

## Tests

With `MINPHYS3D_BUILD_TESTS=ON`, CMake registers one CTest entry per `add_minphys3d_test` target (collision, GJK, broadphase, block solvers, servo stability, regression scenes, etc.), plus **`test_servo_visual_presets_json`**, which loads the **servo** `assets/scenes/visual/vis_servo_*.json` presets (including a zero-gravity pass on `vis_servo_chain.json`) and checks bounded motion and servo angle error over multi-second runs. Set **`MINPHYS_SERVO_JSON_TEST_VERBOSE=1`** when running that test to print per-interval peaks to stderr.

Run from `hexapod-physics-sim/`:

```bash
cd build
ctest --output-on-failure
# or a single test:
ctest -R test_cylinder_collision --output-on-failure
ctest -R test_servo_visual_presets_json --output-on-failure
```

You can also run an executable directly, for example `./build/test_unit_math`.

For **per-frame** contact and servo diagnostics while running a JSON scene from the demo binary, set environment variable **`MINPHYS_JSON_SCENE_DIAG=1`** (writes the same line format as `logs/latest.log` to **stderr** every frame; best with a short `--frames` count).

## Engine notes (short)

- **Gravity** defaults to `(0, -9.81, 0)`; example scenes often use a ground **plane** with normal `(0, 1, 0)`.  
- **World** owns bodies, joints, contacts, manifolds, broadphase proxies, and the constraint solver configuration.  
- **Narrowphase** mixes analytic / specialized manifolds for common pairs (boxes, cylinders, capsules, half-cylinders, …) with convex fallbacks where appropriate.  
- **Determinism**: the contact pipeline can sort manifolds and contacts for stable ordering when enabled in solver config (used heavily by regression tests).

For API details, start from `include/minphys3d/core/world.hpp` and `include/minphys3d/core/body.hpp`.
For a full algorithm walkthrough, see `../docs/ALGORITHMS_PHYSICS_SIM.md`.

## Observation-only simulated sonar

The serve socket accepts the optional version-1 `sonar_sim_protocol.hpp`
query (type 6, 36 bytes) and replies with type 7 (84 bytes). It does not change
the existing config/state wire sizes or protocol revision. Queries contain a
nonce, acoustic-origin offset and unit beam axis in **server body forward/left/up**.
Invalid size/version/reserved fields, zero nonce, non-finite/out-of-bounds
mounts or non-unit axes are rejected. The server observer only uses loopback.

The main physics thread casts from the current chassis pose using the existing
terrain/scene ray machinery; it does not integrate, set targets, configure the
solver or assimilate a correction. The nearest terrain/obstacle/leg hit wins;
only the containing chassis and duplicate terrain attachment are excluded.
Nominal 20 mm–4 m returns are encoded as ideal pulse/range observations.
Missing/out-of-range returns contain no valid range. This is a single geometric
beam, not a full acoustic cone, reflective-material or noise model.
Use the [server launch settings](../hexapod-server/README.md#sonar-mounting-and-physics-simulation).

## Offline committed-substep research journal

Pinocchio builds provide a default-off, read-only accepted-substep journal.
It records only the final committed solver-attempt chain; rolled-back half
steps, held states, invalid timesteps and external corrections cannot expose
stale samples. No wire, authority, solver equation or default changes.

From the repository root, after loading the local Pinocchio environment:

```sh
cmake --build hexapod-physics-sim/build --target capture_native_dynamics_window test_accepted_substep_journal -j2
hexapod-physics-sim/build/test_accepted_substep_journal
hexapod-physics-sim/build/capture_native_dynamics_window \
  --development-only --scenario tripod-stroke --steps 1000 --dt-us 1000 \
  --accepted-substeps
```

The explicit flag emits a separate schema-3
`W2_simulated_articulated_substep_window_header` with actual pre/post states,
torques, free velocity, duration, contact frames/impulses and energy per
committed substep. Without the flag the existing schema-2 capture remains.
The capture compares against an uninstrumented lockstep twin. It rejects
Pinocchio/servo experiment environment overrides.

The bounded journal holds at most 16 accepted substeps. Overflow makes it
unavailable, not a truncated valid history or changed physics. The server's
offline audit/pairing tools consume this explicitly unadmitted source.
Current pairing supports only proven uniform full-duration commits;
variable-duration chains are refused, not guessed from retry counters.

Tests: `native_accepted_substep_journal` and
`native_committed_substep_pairing_roundtrip`.

For a bounded server-driven development replay, the exact opt-in environment
setting `HEXAPOD_ACCEPTED_SUBSTEP_WORK_TRACE=1` serializes the same committed
journal to simulator stderr (`accepted_substep_work_trace`, schema 1). Records
retain the command sequence, outer substep, actual accepted durations, q/v,
free/contact velocities, applied torques, targets, effective servo inertias,
gain scales, contact frames/impulses and mechanical energy. Unavailable or held
chains have an empty sample list, never an attempted prefix. No model query,
constraint, wire field, solver fallback or default is changed. The server test
harness additionally needs `HEXAPOD_TEST_KEEP_SIM_STDIO=1` to retain child output.
Leave both unset outside a bounded diagnostic capture: this is verbose tracing,
not a real-time performance measurement or control-admission signal.

For offline exchange cutpoints, use the Pinocchio test build to replay the
captured substeps. Run from the repository root with the Pinocchio environment
loaded.

```sh
cmake --build hexapod-physics-sim/build --target replay_exchange_cutpoint
hexapod-physics-sim/build/replay_exchange_cutpoint cutpoint.json commands.json trace.txt support
```

`support` appends simulated chassis XYZ to the `contacts` trace. Each row
contains elapsed seconds, then sole clearance, world X, world Z and normal
impulse for each leg in wire order, then peak link angular speed, solver
status and chassis position. The `state` mode appends the resulting Pinocchio
configuration and velocity vectors in model order at double precision.
Use the altered replay state for support and actuator comparisons after a
command changes. The captured command stream retains the original state.

The existing reported actuator work uses **pre-step velocity**. Offline midpoint
work is a separate quadrature; neither closes the full discrete energy balance
without accounting for contact work and numerical integration. Do not label
their difference as proved energy creation. The November 6 exposed-seed census
reconstructs the unchanged PD torques to 4.45e-16 N·m and reproduces the original
trajectory exactly; see the [current campaign](../docs/PRACTICAL_INTERVAL_IMU_INTEGRATION.md#rebound-work-and-reach-census--2026-11-06-development).

## Repository layout reminder

This folder is part of the larger **hexapod** workspace; paths like `../hexapod-opengl-visualiser` assume the usual sibling checkout layout.
