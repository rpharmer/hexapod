# Hexapod

Monorepo for a serial-controlled hexapod robot, containing Linux host control software, Servo 2040 firmware, physics simulation, visualisers, and shared protocol definitions.

Software-only probabilistic fusion can now be inspected through an explicit
`--probabilistic-observe-replay inputs.json` server option (simulation mode,
telemetry required). It is default-off and cannot select a control estimate.
Add `--probabilistic-observe-tilt99` only with that replay to inspect the explicit
nominal-99% tilt observation. Synthetic statistical component tests pass; this
does not grant runtime, physical or driving admission.
See the [server replay workflow](hexapod-server/README.md#probabilistic-fusion-observation-software-only)
and [campaign](docs/PRACTICAL_PROBABILISTIC_FUSION_PLAN.md).

An additional explicit `--probabilistic-observe-interval` replay modifier connects
the separate completed-interval IMU backend to asynchronous server observation
and the viewer. It preserves actual acquisition times and has **no interval
control or uncertainty admission**. See the
[interval integration report](docs/PRACTICAL_INTERVAL_IMU_INTEGRATION.md).
With that interval replay, `--probabilistic-observe-collect-20ms` opts into fixed
20 ms endpoint collection and future-input holdback, matching the statistical
study's timing policy. It is still observation-only; it does not transfer
qualification to live sensors, native contact motion or control.
An additional API-only PhysicsSimBridge tap feeds actual native intervals into
observation. Its opt-in full source now adds step-identified sonar and real
substep-accumulated optical exposures, making native height/velocity observable.
The old IMU-only mode remains available. No native control capability or
uncertainty qualification is granted by this plumbing.

The separate 2026-11-05 native conditional study passes all three marginal
components in **200 total trials**. Test-local feedback still exposes turning
domain exits and below-gate translation; normal/native physical control is not
enabled. See the [conditional results and admission decision](docs/PRACTICAL_INTERVAL_IMU_INTEGRATION.md#frozen-result-and-independent-retained-output-audit).

A separate default-off [C++ simulation consumer](hexapod-server/README.md#statistical-simulation-consumer-default-off-c-api)
can select the synthetic statistical outputs for control with independent safety
and evidence-expiry checks. It cannot use uncoupled file replay or physical
bridges. The longer load/soak is deferred, not passed; global/physical control
qualification remains false.

## Start here

- `docs/ALGORITHMS_OVERVIEW.md` — architecture map for simulation and control algorithms.
- `docs/REFERENCE_FRAMES.md` — frame conventions and transforms across sim/server/visualisers.
- `docs/VISUALISER.md` — OpenGL visualiser overview (observe + command); grows with UI work.
- `docs/VISUALISER_COMMAND_CHANNEL.md` — reverse UDP command protocol and authority model.
- `docs/HARDWARE_LINK_ARCHITECTURE.md` and `docs/HARDWARE_WIFI_BRIDGE_CAMPAIGN.md` — off-robot server and Pi 5 Wi-Fi/USB bridge campaign; physical use is not yet qualified. ESP alternative retained.
- `docs/HARDWARE_IMU_CAMPAIGN.md` — observe-only IMU qualification, ideal physics model and host-only timing/estimator experiments.
- `docs/STATE_ESTIMATION_FUSION_CAMPAIGN.md` — opt-in velocity/IMU shadows and
  test-local continuous relative-estimation work; physical control remains unqualified.
- `docs/NATIVE_SENSOR_CAPTURE_FORMAT.md` — bounded original-byte sensor recording,
  strict offline C++ replay and receipt-versus-acquisition timing limits.
- [Native-evidence auditing and continuous software observation](hexapod-server/README.md#native-evidence-audit-and-continuous-software-observation)
- [Native 100 Hz pipeline replay and interval preparation](hexapod-server/README.md#native-100-hz-replay-and-interval-preparation)
  uses existing local recordings and synthetic-only workers, with no physical
  activation. Native-like rate/phase availability failures remain explicit;
  software delivery is not native or driving qualification.
- Software-only fusion replay: `hexapod-server/build-tests/replay_fusion_shadow`
  exercises bounded ingress, automatic checkpoints and normal loopback telemetry
  using synthetic inputs only; no hardware or control authority. See the
  [runner and uncertainty limits](hexapod-server/README.md#managed-ingress-and-software-only-fusion-replay).
- The [offline shared-input coverage campaign](hexapod-server/README.md#shared-input-coverage-campaign-offline)
  tests whether nominal uncertainty bands contain known synthetic truth; it
  exposes off-prior limits and does not enable physical aiding.
- Its [continuous shared-input prototype](hexapod-server/README.md#continuous-shared-input-prototype-offline)
  models correlated gyro/height/attitude errors and drift within the test-local
  trajectory. It remains offline and uncertified; production fusion is unchanged.
- An explicit [domain-safe update experiment](hexapod-server/README.md#domain-safe-nonlinear-update-offline-experiment)
  retains every hypothesis and the original input bounds; it is not an automatic
  recovery path or a physical-aiding setting.
- The [longer-history nonlinear audit](hexapod-server/README.md#longer-history-nonlinear-uncertainty-audit-offline-only)
  separates propagation, nonlinear conditioning and coordinate observability.
  The 64-frame confidence gate remains red; comparison updates stay offline.
- A [posterior-aware frozen-update experiment](hexapod-server/README.md#posterior-aware-frozen-update-offline)
  corrects local nonlinear means/likelihood by integration; coherent prior
  retention and longer-history qualification still block trajectory rollout.
- [Persistent latent-law contracts and joint-covariance checks](hexapod-server/README.md#persistent-latent-law-and-joint-covariance-offline)
- [Chronological nonlinear reference and remaining integration blocker](hexapod-server/README.md#chronological-latent-reference-offline)
- [Analytic motion integration and retrospective fault experiments](hexapod-server/README.md#analytic-motion-and-retrospective-fault-reference-offline)
  preserve a bounded prior through repeated updates without rebuilding it from
  exported moments. This remains a software-only experiment, not runtime fusion.
- `docs/SERVER_CONFIG_REFERENCE.md` and `docs/PHYSICS_SIM_CONFIG_REFERENCE.md` — complete configuration references.

## Components

- `**hexapod-server/**` — Linux host application that loads calibration/configuration, runs real-time control loops, and communicates with firmware over framed serial packets.
- `**hexapod-client/**` — Pimoroni Servo 2040 (RP2040) firmware that drives 18 servos, handles handshake/lifecycle state, and serves sensing + power commands.
- `hexapod-esp32-bridge/` — standalone FNK0104N ESP-IDF bridge project; listener disabled by default, separate secure mutual-TLS profile awaiting board tests.
- `hexapod-pi-bridge/` — selected Pi 5 Linux TLS/USB bridge, diagnostics-only by default;
  standalone observation-only IMU/flow/sonar readers, inactive sensor packaging and offline replay.
- `**hexapod-common/**` — shared protocol constants, IDs, and framing helpers used by both host and firmware.
- `**hexapod-physics-sim/**` — headless rigid-body simulation engine/demo used for offline control testing and serve-mode state exchange.
- `**hexapod-opengl-visualiser/**` — native OpenGL visualiser for sim scene packets and server telemetry overlays.
- `**hexapod-visualiser/**` — additional visualiser tooling and experiments.
- `**docs/**` — architecture, algorithms, frame conventions, and configuration references in addition to hardware/firmware guides.

## Repository layout

```text
hexapod/
├── README.md
├── docs/                        # architecture + algorithms + config references
├── hexapod-common/              # shared protocol and framing
├── hexapod-server/              # host runtime and control loops
├── hexapod-client/              # firmware (RP2040 Servo 2040)
├── hexapod-esp32-bridge/        # FNK0104N ESP32-S3 firmware; default listener off
├── hexapod-pi-bridge/           # selected Pi 5 TLS/USB bridge; diagnostics default
├── hexapod-physics-sim/         # rigid-body simulation + serve mode
├── hexapod-opengl-visualiser/   # native visualiser
├── hexapod-visualiser/          # additional visualiser tooling
└── scripts/                     # verification and workflow helpers
```

## End-to-end communication flow

### Current hardware path (USB serial)

1. Server parses `hexapod-server/config.txt`.
2. Server opens serial transport (commonly `/dev/ttyACM0`).
3. Server performs protocol handshake and uploads calibrations.
4. Runtime loop exchanges heartbeat, motion, power, and sensing commands with firmware.

The selected physical deployment keeps the server off the robot and adds a
Pi 5 Wi-Fi-to-USB bridge/sensor hub, retaining direct USB for development.
The client has an opt-in dual-port build. Both bridge implementations and the
server have an authenticated, explicitly selected Wi-Fi software path, but
neither actuation-capable bridge path has been deployed or physically qualified;
the Pi has only a manually started diagnostics-only installation. It is **not
approved for powered robot use**. See
[the link architecture](docs/HARDWARE_LINK_ARCHITECTURE.md).

The server selects USB by default. For a future qualified Wi-Fi installation,
launch from `hexapod-server/` with `Runtime.Mode = "serial"` and explicitly
provide `--hardware-link wifi --hardware-host <Pi IPv4> --hardware-port 9872`
plus `--hardware-ca-file`, `--hardware-client-cert` and
`--hardware-client-key`. See [the server's full command example](hexapod-server/README.md)
and [Pi bridge runbook](hexapod-pi-bridge/README.md). From the repository root,
build/test the service with `cmake -S hexapod-pi-bridge -B hexapod-pi-bridge/build`,
`cmake --build hexapod-pi-bridge/build`, and
`ctest --test-dir hexapod-pi-bridge/build --output-on-failure`. Do not use this
path with motor power until the hardware campaign's safety gates pass.
The [robot-specific credentials and diagnostics-only service package](hexapod-pi-bridge/README.md#supervised-deployment)
were installed on the Pi on 2026-10-05. The service is `static` and currently
inactive; it has not been enabled for automatic boot. The narrow bridge-port
firewall is active. CA private keys still require offline relocation, and no
actuation-capable service has been installed.
An [offline-reviewable, manual-only drive-service template](hexapod-pi-bridge/README.md#review-only-async-drive-unit-not-installed)
is kept separate from that installed diagnostics package; it is not a powered
driving procedure.
An explicit `wifi-async` path is host-tested end to end with a pseudo-USB Pico
and a one-use re-arm gate. Short Pi-local and cross-host tests also passed on
the actual Pi/Servo 2040 pair with the servo power rail disconnected. It is
**not approved for powered driving**; loaded Wi-Fi timing and physical safe
state remain open. The Servo 2040 needs the safe-boot/watchdog firmware for
this path to negotiate. See the [campaign](docs/HARDWARE_WIFI_BRIDGE_CAMPAIGN.md).

For the connected IMU, the [read-only bench runbook](hexapod-pi-bridge/README.md#read-only-imu-bench-not-estimator-integration)
captures Windows COM-port bytes without sending module commands, then replays
them with `python3 hexapod-pi-bridge/tools/yahboom_imu.py <capture.jsonl>` from
the repo root. This is not estimator or actuator integration.
The [separate identification/calibration helpers](hexapod-pi-bridge/README.md#deliberate-imu-identification-and-calibration)
offer a firmware-only query and an explicitly enabled magnetometer calibration.
Both have a no-port `-DryRun` preview; calibration changes stored corrections
and must wait for an operator ready to rotate the module. Neither runs as
part of capture or bridge startup.
Offline rate/mode previews are available without opening a port:
`python3 hexapod-pi-bridge/tools/yahboom_imu.py --preview-report-rate-hz 50` or
`--preview-algorithm 6`. See the [preview and evidence rules](hexapod-pi-bridge/README.md#offline-ratemode-previews).
These encode requests only; live configuration and device confirmation are
not implemented yet. A [separate continuous Linux/Pi reader](hexapod-pi-bridge/README.md#continuous-linuxpi-imu-reader)
now produces local, read-only JSONL with per-channel freshness, reconnect
epochs and bounded output. From repo root:
`python3 hexapod-pi-bridge/tools/read_imu_linux.py --serial-device /dev/serial/by-id/REPLACE_WITH_YOUR_IMU`.
It does not change module settings or qualify the IMU for control. An opt-in
[observe-only sensor path](docs/IMU_OBSERVATION_PROTOCOL.md) now connects a
separate mutual-TLS sender to the off-robot observer and visualiser panel.
Recorded captures can exercise it without hardware; actual Pi tests are
deferred. No sensor data enters robot control and neither service starts automatically.
The acquired MTF-02P has separate, unqualified MicoLink/MSP capture paths. Its
selected Pi 5 GPIO14/15 UART0 connection and receive-only acquisition have now
been tested on the Pi; see the
[manual configuration and read-only preflight](hexapod-pi-bridge/README.md#mtf-02p-software-only-acquisition)
and the [explicit offline range-compensation candidate](hexapod-pi-bridge/README.md#explicit-experimental-range-compensation--offline-only).
The mounted ranger's bias remains under investigation; no corrected sensor
measurement or physical velocity has been promoted into robot control.
A standalone [C++ HC-SR04 range observer](hexapod-pi-bridge/README.md#hc-sr04-downward-range-observer-c)
is prepared for Pi5 GPIO17/27 with level conversion. It defaults to a
hardware-free preview. Temporary ceiling testing established basic operation;
the new downward mount initially read~79 mm against a174 mm wood reference.
Increasing support clearance changed the median to176.46 mm, strongly supporting
earlier obstacle detection. The174 mm reference was measured to the shield,
so acoustic-origin and full range qualification remain pending, as do electrical idle-low and pulse
timing qualification. A logged startup guard separates handover Echo
activity from requested samples. An explicit
[mutual-TLS sonar telemetry path](hexapod-server/README.md#sonar-observation-telemetry-opt-in)
now connects the Pi reader to server diagnostics; it is off by default.
Bounded live trials confirmed delivery into a software-sim server. On the
reviewed main-hub path, a later60 s polling trial kept all active observations
fresh; streaming still had six correctly rejected stale telemetry records.
No automatic sonar service is enabled.
Mount settings, a physics-scene beam model, a visualiser sonar panel and
disabled-by-default service packaging are now available. See the
[sonar software campaign](docs/SONAR_SOFTWARE_COMPLETION_CAMPAIGN.md).
MTF shadow comparison and sensor-control promotion remain deferred.
The [optical-flow campaign](docs/OPTICAL_FLOW_INTEGRATION_CAMPAIGN.md) adds a
separate C++ UART/TLS producer, asynchronous server observations, an ideal
physics sensor and visualiser panel. Observation remains off by default.
A separate [experimental planar velocity aid](docs/STATE_ESTIMATION_FUSION_CAMPAIGN.md)
now has software replay and explicit physics-sim opt-ins; physical aiding is
blocked pending authenticated mapped IMU ingress and sensor qualification.
It does not provide position/heading fusion or navigation-ready odometry.
An [authenticated native IMU and relative-odometry shadow path](hexapod-server/README.md#authenticated-body-imu-and-relative-odometry-shadow-opt-in)
now supplies mapped gyro to diagnostic copies, with segmented X/Y position and
relative attitude checks. This remains default-off and separate from live control.
A separate [explicit IMU report-rate bench workflow](hexapod-pi-bridge/README.md#explicit-yahboom-report-rate-trial)
now prepares 10–100 Hz changes and per-channel receipt-cadence audits; hardware
application remains deferred and the ordinary IMU producer is still receive-only.
A [shared configuration workflow](hexapod-pi-bridge/README.md#explicit-yahboom-configuration-and-firmware-query)
also provides guarded 6/9-axis algorithm requests and a separate firmware query,
without inferred settings/readback, calibration/reset or automatic activation.
By default sonar neither drives servos nor feeds robot control. An explicit
[experimental STAND and separately opted-in guarded WALK height aid](hexapod-server/README.md#experimental-sonar-height-aid-opt-in)
can now influence estimated body Z with bounded corrections; it is off by
default and has not been activated or physically qualified.
An opt-in push/freshness-fence experiment now survives delayed valid data
without labeling it malformed. Plain network probes reproduce the remaining
latency independently of sonar/TLS. The main-hub AP preference is now applied
on Windows and the Pi. Authenticated polling improved to6.8 ms p95/7.9 ms
maximum in the bounded trial; clock checks and software lease tests passed,
but live asynchronous driving and sustained clock bounds remain unqualified.
See [main-hub session preparation and rollback](hexapod-pi-bridge/README.md#main-hub-wi-fi-preference--2026-10-14).
The extender remains available to other devices; freshness limits are unchanged.
The [production-TLS rail-off async remesure](docs/HARDWARE_WIFI_BRIDGE_CAMPAIGN.md#main-hub-production-tls-rail-off-async-remesure--2026-10-14)
passed unchanged-target, starvation and expired-target checks after replacing
the USB cable and correcting an ACK-gated bench producer. The installed Pi
manifest and service settings now use the replacement Servo2040; deployment
verification passed with both bridges inactive. The longer rail-off test was
deferred at the owner's request. This is not powered-driving qualification or automatic startup.
The [post-change remesure](docs/HARDWARE_IMU_CAMPAIGN.md#main-hub-authenticated-sonar-and-clock-remesure--2026-10-14)
also fixes a coarse Windows clock reading in the bench diagnostic, not robot timing.
For the newly attached foot switches, a separate
[rail-off contact census](hexapod-pi-bridge/README.md#rail-off-contact-switch-census-replacement-servo-2040)
is prepared; it cannot run until the replacement Servo 2040 has verified
safe-boot firmware and its servo power rail is physically disconnected.

For a hardware-free IMU display review, build the visualiser and run from repo root:
`python3 scripts/preview_imu_recording.py /path/to/EXISTING-CAPTURE.jsonl`.
It uses disposable test credentials and isolated loopback ports, labels the
recorded source, and closes after 30 seconds (or window close/Ctrl+C). The
visualiser's new `--observe-only` disables all command traffic; `--imu-panel`
opens the separate sensor window. [Preview options and QA](docs/IMU_OBSERVATION_PROTOCOL.md#one-command-local-recorded-preview).

Add `--shadow-output /path/to/NEW-SHADOW.jsonl` for an opt-in, hardware-free
gyro/gravity estimate log (new private file, no overwrite). It stays outside
robot control; mounting and relative yaw remain unqualified. The separate
observer's `--shadow-jsonl` and mounting/filter options are documented in the
[shared source/shadow contract](docs/IMU_OBSERVATION_PROTOCOL.md#shared-source-contract-and-optional-shadow-estimator).
The simulated IMU's gyro/body-rate and angular correction now agree with the
[orientation frame derivative](docs/REFERENCE_FRAMES.md#33-server-worldbody-velocity-conversion);
the ideal synthetic accelerometer now includes net physical acceleration minus
configured gravity (at chassis COM). Selectable noise, bias and delay in live
physics remain future work.
Physics protocol revision 2 requires rebuilding the server and simulator together;
mixed handshake revisions are rejected. Physical/replayed input remains outside control.

For independent sensor-timing experiments, run from repo root:
`python3 hexapod-server/tools/imu_timing_campaign.py --case stand --require-accuracy`.
This **host-only analytic** harness samples at 25 Hz independently of polling;
delay/jitter/dropout/restart and deterministic bias/noise are opt-in. It does not
change the ideal live physics sensor or open hardware/control connections.
The default all-case run exposes false tilt during acceleration; the dropout
profile also exposes yaw lag. Results do not qualify the estimator.
[Options, private JSONL outputs and campaign](docs/IMU_OBSERVATION_PROTOCOL.md#host-only-analytic-timing-campaign).

For the explicitly isolated motion-aware comparison, append
`--estimator motion-aware --motion-evidence fixture-velocity`. This supplies
**ideal auxiliary motion evidence**, not physical odometry or robot commands.
The candidate reports conditional uncertainty and withholds over-age predictions;
it is not enabled in the physical observer or robot control. See [the candidate
contract and limits](docs/IMU_OBSERVATION_PROTOCOL.md#motion-aware-candidate-explicit-auxiliary-input-not-a-physical-option).

A separate explicit branch, `--estimator noise-aware --motion-evidence sampled-velocity
--case smooth_acceleration`, tests smoothed correction with independently sampled,
noisy/delayed velocity. It waits for delivered endpoints, retains original IMU
age and reports motion-model violations separately from tilt accuracy. These
are synthetic experiments, not physical odometry or a control source. See
[noise/timing assumptions and remaining limits](docs/IMU_OBSERVATION_PROTOCOL.md#noise-aware-candidate-sampled-delayed-velocity).

For the separate **host-only direct-fusion prototype**, use
`python3 hexapod-server/tools/imu_timing_campaign.py --estimator direct-velocity --motion-evidence point-velocity --case rotating_translation --sensor-point-body-m .05 0 0 --require-accuracy`.
It uses independently sampled world-frame velocity at the IMU point and
acquisition-time replay, without differentiating velocity into acceleration.
It is not connected to the physical observer or robot control. Startup under
acceleration, dynamic gaps, heading bias and real-time cost remain open. A
strict, truth-free synthetic packet replay is available with
`python3 hexapod-server/tools/imu_velocity_replay.py hexapod-server/tests/fixtures/imu_velocity_stand_replay_v1.json`.
It checks measurement quality, timestamps, source epochs and fail-closed
validity without claiming that a physical velocity source exists.
[Reproducer and limits](docs/IMU_OBSERVATION_PROTOCOL.md#direct-velocity-candidate-test-local-error-state-fusion).

The direct-fusion prototype also has a **test-only physics-sim velocity feed**:
it samples chassis twist at the IMU point with its own timing/noise and scores
against simulator truth only in the test. It changes no physical or control
path. [Live CTest command and limitations](docs/HARDWARE_IMU_CAMPAIGN.md#temporary-physics-sim-velocity-feed--2026-09-29).
The follow-up `imu_physics_velocity_motion` CTest exercises forward walking,
stopping and turning through the existing gait harness with a virtual COM
IMU; it does not enable real-robot velocity aiding. The longer
`imu_physics_velocity_fault_campaign` CTest repeats that gait three times
with separate synthetic noise seeds and challenges velocity bias, frame
direction, timestamp offset and a source restart. It reports both withheld
estimates and wrong estimates that remain published.

### Simulation path (`sim` / `physics-sim`)

1. Server runs in simulator mode using `config.sim.txt` or `config.physics-sim.txt`.
2. `hexapod-server` executes control loops against a synthetic bridge or the articulated physics bridge.
3. Use `physics-sim` for locomotion validation: it is the first-class check for physically plausible
   commands, contacts, and servo dynamics. The synthetic `sim` bridge remains useful for fast
   protocol/runtime tests but is not evidence that a motion is physically safe.
4. Telemetry and/or sim scene packets stream to visualisers for inspection.

Protocol source of truth:

- `hexapod-common/include/hexapod-common.hpp`
- `hexapod-common/include/framing.hpp`
- `docs/FIRMWARE.md`

## Quick start

### Host (server)

```bash
cd hexapod-server
cmake -S . -B build
cmake --build build -j
./build/hexapod-server
```

For simulator-first runs, use `hexapod-server/config.sim.txt` (or physics bridge config) and the scripts in `scripts/` below.

### Firmware (client)

```bash
cd hexapod-client
cmake -S . -B build -DHEXAPOD_CLIENT_SETUP_SDKS_ONLY=ON
cmake --build build --target setup-sdks
cmake -S . -B build -DHEXAPOD_CLIENT_SETUP_SDKS_ONLY=OFF
cmake --build build --target hexapod-client
```

Flash by copying `hexapod-client/build/hexapod-client.uf2` to the board in BOOTSEL mode.

### Firmware host tests (native)

```bash
cd hexapod-client
cmake --preset host-tests
cmake --build --preset host-tests -j
ctest --preset host-tests --output-on-failure
```

## Unified verification entrypoint

Run the default repository quality gates from the repository root:

```bash
cd <repo-root>
./scripts/verify.sh
```

This single command runs, in order (fail-fast):

1. Physics simulator build
2. `hexapod-server` CMake test preset (`tests`)
3. `hexapod-client` firmware host-test preset (`host-tests`)
4. Shared bridge policy tests through the ESP host-test project (no ESP-IDF or board required)
5. Pi bridge build and mutual-TLS/pseudo-USB integration tests (Linux, Python and OpenSSL required)
6. Lightweight server scenario smoke (`scenarios/01_nominal_stand_walk.toml`) when available

Each section prints clear markers so CI and local runs can quickly identify where failures occur.

## OpenGL visualiser flow

To start the OpenGL visualiser without manually rebuilding each time:

```bash
cd <repo-root>
scripts/run_visualiser.sh -- --udp-port 9870
```

For simulator-mode scenario sweeps without copying configs by hand:

```bash
cd <repo-root>
scripts/run_server_scenarios.sh
```

To launch the server and visualiser together in simulator mode:

```bash
cd <repo-root>
scripts/run_sim_stack.sh
```

Optional scenario-run example:

```bash
cd <repo-root>
scripts/run_sim_stack.sh --scenario scenarios/01_nominal_stand_walk.toml
```

Run the same nominal scenario through the articulated physics stack (without an attached controller):

```bash
cd <repo-root>
scripts/run_physics_stack.sh \
  --scenario hexapod-server/scenarios/01_nominal_stand_walk.toml \
  --controller-optional
```

The staged simulation qualification inventory for
[roadmap §2](docs/LOCOMOTION_ROADMAP.md#2-make-simulation-qualification-routine)
is listed by ``python3 scripts/list_qualification_catalogue.py`` and documented
in [docs/QUALIFICATION_CATALOGUE.md](docs/QUALIFICATION_CATALOGUE.md)
(observation-only; defaults stay off).

The [gait handoff experiment](hexapod-server/README.md#opt-in-gait-handoffs)
is available as an opt-in for native lockstep simulation. Run its timing
replays with ``python3 scripts/qualify_gait_handoffs.py --output /tmp/hexapod-handoff-check``
from the repository root after building the server and simulator. Use
the simulation-only `--unpaced` option for faster screening, then repeat
any qualifying candidate with wall pacing. The [yaw controls and travel audit](docs/PLAN_WAVE_SWING_EXECUTION.md#body-frame-travel-and-yaw-controls)
compare requested, issued and simulator travel during the WAVE opening. Add
`--extended --release-clock` to evaluate the late support-release clock.

Add `--shared-landing --tripod-bounded-return` to screen the bounded
WAVE-to-TRIPOD return with native simulation feedback. Select
`--case double-exchange` with those options to require two observed
extended returns in one continuous replay. Add `--tripod-travel-audit`
to compare the next release's forecast with the issued joint path.
Select `--case double-exchange-yaw-ramp` to compare a 200 ms yaw
handoff ramp with the same normal-height double-exchange gates.
Add `--wave-motion-shadow --keep-traces` to record WAVE body-motion
forecasts and compare WAVE/TRIPOD swing timing with measured clearance,
contact and load.
The simulation-only `--wave-step-executor` experiment gives one fitted WAVE
step its own clock and checks for flight and landing. See the
[WAVE execution campaign](docs/PLAN_WAVE_SWING_EXECUTION.md#single-owner-executor-pilot-2026-11-24)
for replay results.
Add `--wave-load-transfer` to screen an unsafe late WAVE release using
measured support loads.
Use `--wave-support-exchange` for the simulation trial that plans load
transfer and swing together. Add `--wave-sampled-flight-audit` with
`--wave-ascent-wait` to compare rate-limited commands during a release check.

Use `--tripod-group-return` with the measured-return settings to verify a
shared three-foot departure in the falling-height replay. Add
`--case wave-tripod-fall-5-early` for the earlier transition, or
`--case wave-tripod-fall-raised-r2` and `--case wave-tripod-fall-raised-l1`
to check loaded support on a raised platform during the group swing.
[TRIPOD group release](docs/PLAN_WAVE_SWING_EXECUTION.md#resume-ordinary-tripod-from-measured-group-touchdown)
Use `--case wave-tripod-repeated-diagonal` for repeated handoffs with a
diagonal command, or `--case wave-tripod-stop-in-flight`,
`--case wave-tripod-stop-in-handback` and `--case wave-tripod-reverse-in-handback`
to check interruption and recovery.
[Changing commands during group return](docs/PLAN_WAVE_SWING_EXECUTION.md#repeated-handoffs-under-changing-commands)
The last-issued and lift-first swing entries have
[scoped replay experiments](hexapod-server/README.md#opt-in-gait-handoffs).
Use the simulation-only `--wave-stance-load-feedback` option to compare
[normal-load control during prepared WAVE takeoff](hexapod-server/README.md#opt-in-gait-handoffs).
Add `--wave-following-receivers` to that comparison to preload the next
booked receiving set before release and keep a plane-level receiver in the
owned flight's one-interval support bridge.
Use `--wave-support-backup` and
`--tripod-rebase-loaded-release` to compare a continuous TRIPOD liftoff
after a measured WAVE reservation. A later WAVE stance foot stays on its
issued horizontal command when the planned step exceeds swing height, and
an ordinary TRIPOD stance step of that size moves at the joint-rate limit.
The simulation-only `--wave-vertical-departure` experiment fits a vertical
lift and the remaining swing inside the existing measured handoff slot.
It requires `--wave-support-backup`, `--measured-handoff` and `--wave-ascent-wait`.

The simulation-only `--contact-wave-fallback` screen measures WAVE continuation
during a deferred TRIPOD request. See the [server replay options](hexapod-server/README.md)
for the entry conditions and scoring. The opt-in
`--contact-wave-owned-steps` probe exercises two sequential lift and loaded
touchdown attempts under a braked body demand.
The three probe cases cover the nominal TRIPOD request and requests one
5 ms tick earlier or later.
Add `--wave-stance-handback` to compare a bounded vertical return to
stance when a prepared lift is deferred. Both options are opt-in.

Use the same measured-return settings with
`--case wave-opening-stop-during-drain`,
`--case wave-opening-stop-during-height-hold` or
`--case wave-opening-reverse-during-height-hold` to check fresh support
when an incoming WAVE opening is interrupted.
[WAVE opening interruptions](docs/PLAN_WAVE_SWING_EXECUTION.md#reacquire-wave-stance-after-a-stop-or-reversal)
The `--case double-exchange-yaw-ramp-contention` replay verifies two fitted TRIPOD returns.
[Yaw-ramp replay settings and qualification results](docs/PLAN_WAVE_SWING_EXECUTION.md#two-fitted-returns-on-the-yaw-ramp-route)

Supported physics-sim motion scenarios use native fusion in lockstep by
default. To watch forward, reverse, strafe and turn segments, run from the
repository root:

```bash
scripts/run_physics_stack.sh \
  --server-config hexapod-server/config.physics-sim-wsl.txt \
  --scenario hexapod-server/scenarios/native_fusion_preview.toml \
  --controller-optional
```

Lockstep preserves 5 ms simulation steps and lets a slow step take longer in
wall time. The visualiser's **Native fusion (simulation)** section shows the
timing policy and the applied estimate's age. The [server README](hexapod-server/README.md#native-fusion-scenario-preview)
describes the separate real-time pipeline experiment.
For a comparison with the previous estimator, append `-- --native-fusion legacy`.

The optional `--serve-preview-stride 3` launcher argument sends a scene frame
every third physics step, about 67 Hz with the 5 ms simulation period.

Walking applies the contact-referenced swing-clearance correction by
default. For an A/B comparison from the repository root, prefix a server or
stack launch with `HEXAPOD_SWING_CONTACT_CLEARANCE_SCREEN=0` to disable just
that correction; `=1` explicitly enables it. This does not change the
Pinocchio physics-solver mode or the safety limits.

For a **serial-connected robot** (or when `hexapod-server` runs on a different machine), run server telemetry with an explicit OpenGL visualiser IP:

```bash
# on the server machine
cd <repo-root>
scripts/run_server_with_telemetry.sh --mode serial --telemetry-host <VISUALISER_IP> --telemetry-port 9870
```

```bash
# on the OpenGL visualiser machine
cd <repo-root>
scripts/run_visualiser.sh -- --udp-port 9870
```

The OpenGL visualiser is the primary native GUI for the project. It can render both
`hexapod-physics-sim` scene packets and live `hexapod-server` telemetry, including
joint angles, navigation state, fusion diagnostics, and terrain overlays.

## Development workflow

Use this loop when iterating on protocol/control changes that affect both host and firmware:

1. Update protocol IDs/payloads in `hexapod-common/include/hexapod-common.hpp`.
2. Update firmware handlers in `hexapod-client/*commands*.cpp` / router code.
3. Update host-side transport/control consumers in `hexapod-server/src/*`.
4. Run server tests in simulator mode before hardware testing.

Suggested verification commands:

```bash
cd hexapod-server
cmake --preset tests
cmake --build --preset tests -j
ctest --preset tests --output-on-failure
```

```bash
cd hexapod-client
cmake --preset host-tests
cmake --build --preset host-tests -j
ctest --preset host-tests --output-on-failure
```

Then run a scenario sweep in simulator mode:

```bash
cd hexapod-server
cp config.sim.txt config.txt
for s in scenarios/*.toml; do
  ./build/hexapod-server --scenario "$s" || break
done
```

## Documentation map

- `hexapod-server/README.md` — host runtime architecture, simulation flow, and test commands.
- `hexapod-client/README.md` — firmware build/flash workflow and protocol command handling notes.
- `docs/ALGORITHMS_OVERVIEW.md` — index for simulation and server locomotion algorithm documentation.
- `docs/ALGORITHMS_PHYSICS_SIM.md` — physics-sim step, collision, solver, TOI, and sleep algorithms.
- `docs/ALGORITHMS_SERVER_LOCOMOTION.md` — server locomotion roles, module interactions, and control flow.
- `docs/ALGORITHMS_SERVER_CONFIG_TELEMETRY.md` — config-to-runtime and telemetry mapping for control diagnostics.
- `docs/ALGORITHMS_GLOSSARY.md` — terminology glossary for supervisors, governors, modules, and solver concepts.
- `docs/ALGORITHMS_TRACEABILITY_CHECKLIST.md` — source-to-doc coverage checklist.
- `docs/REFERENCE_FRAMES.md` — canonical frame conventions and transforms across sim, server, visualiser, and sensors.
- `docs/VISUALISER.md` — OpenGL visualiser overview, ports, UI map, and extension guide.
- `docs/VISUALISER_COMMAND_CHANNEL.md` — visualiser→server UDP command protocol (scenarios / nav / motion).
- `docs/SERVER_CONFIG_REFERENCE.md` — exhaustive `hexapod-server` TOML key reference, validation ranges, and consumers.
- `docs/PHYSICS_SIM_CONFIG_REFERENCE.md` — exhaustive `hexapod-physics-sim` CLI/JSON/terrain/serve configuration reference.
- `docs/CONFIG_DOCS_COVERAGE.md` — parser-to-doc coverage checklist for server and simulator config surfaces.
- `docs/FIRMWARE.md` — wire protocol framing, constants, and payload definitions.
- `docs/FIRST_POWERED_BRINGUP.md` — supported-robot power gates, completed single-joint trials and opt-in single/pair/sequential-neutral bench tools; loaded stance/gait remain unqualified.
- Local weight-transfer cues and LED-only rehearsal: see [Pi bridge instructions](hexapod-pi-bridge/README.md#local-cues-for-a-separately-approved-caught-weight-transfer). Chat-only timing is disabled; servo power remains off until a separately approved trial.
- `docs/SERVO_POWER_CHARACTERISATION_CAMPAIGN.md` — aggregate rail statistics,
  separate supply startup from PWM/motor enable and warm movement; simultaneous
  all-servo enable remains unqualified.
- `docs/HARDWARE.md` — mechanical/electrical build reference and dimensions.
- `docs/EXTENDING_IO_AND_HARDWARE.md` — how to add new control input devices and hardware bridge backends.
- `docs/WSL_XBOX_CONTROLLER.md` — Xbox Wireless Adapter (`045e:02e6`) into WSL2 via usbipd + xone; daily attach helpers `scripts/attach_xbox_wsl.ps1` / `scripts/find_xbox_evdev.sh`.

## Safety notes

- Validate relay defaults, servo enable sequencing, and emergency stop behavior before full-body motion testing.
- Start with the robot unloaded and low-amplitude commands after calibration changes.
- Prefer simulator mode (`hexapod-server/config.sim.txt`) for early control-policy validation.
- Keep one hand on power disconnect / E-stop whenever first exercising new gait or calibration logic on hardware.
