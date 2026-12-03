# Gait operating envelopes

Observation-only inventory for
[LOCOMOTION_ROADMAP §3](LOCOMOTION_ROADMAP.md#3-qualify-gaits-as-operating-envelopes).
Defaults stay off. Physical work remains deferred. This document does **not**
promote a release profile or automatic gait selection.

List the machine-readable table from the repository root:

```bash
python3 scripts/list_gait_operating_envelopes.py
python3 scripts/list_gait_operating_envelopes.py --json
python3 scripts/list_gait_operating_envelopes.py --gait WAVE
python3 scripts/list_gait_operating_envelopes.py --axis speed
python3 scripts/list_gait_operating_envelopes.py --screen wave-height
python3 scripts/list_gait_operating_envelopes.py --screen tripod-joint-rate
python3 scripts/list_gait_operating_envelopes.py --screen tripod-strafe
python3 scripts/list_gait_operating_envelopes.py --screen tripod-diagonal
python3 scripts/list_gait_operating_envelopes.py --screen tripod-reverse-diagonal
python3 scripts/list_gait_operating_envelopes.py --screen ripple-slow
python3 scripts/list_gait_operating_envelopes.py --screen ripple-breadth
python3 scripts/list_gait_operating_envelopes.py --screen ripple-yaw-diagonal
python3 scripts/list_gait_operating_envelopes.py --screen wave-strafe
python3 scripts/list_gait_operating_envelopes.py --screen governor-refusal
python3 scripts/list_gait_operating_envelopes.py --screen limiting-leg
python3 scripts/list_gait_operating_envelopes.py --screen cadence
python3 scripts/list_gait_operating_envelopes.py --screen independent-cadence
python3 scripts/list_gait_operating_envelopes.py --screen default-profile
```

Axes under test (roadmap §3): **speed**, **direction**, **yaw**, **cadence**,
**body height**. Record limiting leg / mechanism when a case scores them;
many existing harnesses still report only route-level gates.

## Default-supported seed (simulation)

These are the first fixed-gait points treated as the **default supported**
seed for envelope work. They reuse existing harnesses; they are not a
promotion of new flags.

| Gait | Role | Speed | Direction | Yaw | Cadence | Height | Harness / case | Margins scored today | Status |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| WAVE | Slow travel + clearance | 0.05 m/s | +X | 0 | scheduler default | 0.14 m | `test_physics_sim_wave_slow_walk_foot_clearance` | `commanded_body_height_m`, `max_body_undershoot_m`, `min_foot_tip_world_z_m`, `swing_contact_loss` | **Seed** |
| WAVE | Recovery / interruption | scenario | diagonal / stop / reverse | 0 | scenario | ~0.12 m | qualify `BATCH5_ROUTE_MATRIX` stop/reverse (+ measured-handoff stack, opt-in) | Clearance, penetration, progress ≥70%, interruption ownership | **Seed** (handoff) |
| TRIPOD | Steady forward | 0.08 m/s | +X | 0 | scheduler default | 0.14 m | regression `steady_forward_walk` | Fault/holds/strides/tilt retain | **Seed** |
| TRIPOD | Slow forward clearance | 0.06 m/s | +X | 0 | scheduler default | 0.14 m | `test_physics_sim_slow_fwd_walk_foot_clearance` | Clearance, contact loss, body undershoot | **Seed** |
| RIPPLE | Slow forward | 0.06 m/s | +X | 0 | scheduler default | 0.14 m | motion_performance `gait_compare_ripple` | Forward-like tracking / FK clearance / fault-free | **Seed** |
| TRIPOD | Steady travel + joint rate | 0.20 m/s | +X | 0 | scheduler default | config height | `test_physics_sim_walk_distance` forward | Distance / speed / height + servo target-rate retains | **Mapped** (see joint-rate section) |

## Direction-axis expansion

Cheapest closed expansion beyond forward-only for TRIPOD steady travel:

| Gait | Role | Speed | Direction | Yaw | Height | Harness / case | Status |
| --- | --- | --- | --- | --- | --- | --- | --- |
| TRIPOD | Steady reverse | 0.20 m/s | heading π (−X) | 0 | config height | `test_physics_sim_walk_distance` reverse | **Mapped** (existing; now envelope-catalogued) |

WAVE airborne reverse remains under the BATCH5 interruption seed above, not
as a sustained reverse envelope.

## Yaw-axis expansion (TRIPOD spot turns)

Default-supported spot turns at ±0.45 rad/s, height 0.14 m, scheduler
cadence. Both directions share the same retain bounds; the signed Δψ check
is required.

| Gait | Role | Yaw | Height | Harness / case | Limiting mechanism | Status |
| --- | --- | --- | --- | --- | --- | --- |
| TRIPOD | Spot +yaw | +0.45 rad/s | 0.14 m | regression `turn_in_place` | translation_and_path_bounds (longer windows tip via rapid body rate / clearance) | **Mapped** |
| TRIPOD | Spot −yaw | −0.45 rad/s | 0.14 m | regression `turn_in_place_negative` | same | **Mapped** |

Limiting leg is unset on these rows (route-level gates only). Focused screen:

```bash
cd hexapod-server
cmake --build --preset tests -j2 --target test_locomotion_regression_suite
./build-tests/test_locomotion_regression_suite --case turn_in_place
./build-tests/test_locomotion_regression_suite --case turn_in_place_negative
```

## Height-axis expansion (WAVE)

Default-supported WAVE body-height ladder under the qualify handoff plant.
Named retain fields (shared `WAVE_HEIGHT_ENVELOPE_RETAINS`):

- `swing_clearance` (middle clearance > 1 mm)
- `peak_penetration_m` (< 3 mm)
- `command_progress` (≥ 70%)
- `loaded_owned_wave_landings_verified`
- `solver_status`

Plus physics-sim slow seed retains at 0.14 m: `commanded_body_height_m`,
`max_body_undershoot_m`, `min_foot_tip_world_z_m`, `swing_contact_loss`.

| Gait | Role | Height | Case | Limiting mechanism | Status |
| --- | --- | --- | --- | --- | --- |
| WAVE | Slow clearance seed | 0.14 m | `wave_slow_walk_foot_clearance` | body_undershoot_and_foot_clearance | **Seed** |
| WAVE | Height level | 0.120 m | `wave-tripod-height-level` | swing_clearance_and_penetration | **Mapped** |
| WAVE | Height rise | 0.155 m | `wave-tripod-height-rise` | swing_clearance_and_penetration | **Mapped** |
| WAVE | Height fall | 0.110 m | `wave-tripod-height-fall` | swing_clearance_and_penetration | **Mapped** |

Raised-platform / neighbor-fall variants stay disturbance inventory. Focused
screen:

```bash
python3 scripts/list_gait_operating_envelopes.py --screen wave-height
# Optional live qualify (opt-in exchange flags as needed; defaults remain off):
python3 scripts/qualify_gait_handoffs.py --unpaced --jobs 1 \
  --wave-support-exchange \
  --case wave-tripod-height-level \
  --case wave-tripod-height-rise \
  --case wave-tripod-height-fall \
  --output /var/tmp/hexapod-wave-height-envelope
```

## Joint-rate margins (TRIPOD 0.20 m/s)

Default-supported TRIPOD steady travel at commanded 0.20 m/s, scored for
servo target-rate headroom against
`kServoNoLoadSpeedRadPerSec` (≈ 7.48 rad/s). Named retains
(`TRIPOD_JOINT_RATE_ENVELOPE_RETAINS`):

- `maximum_servo_target_rate_radps`
- `maximum_servo_target_rate_by_joint_radps` (coxa / femur / tibia)
- `servo_target_rate_above_no_load_samples` (retain == 0)
- `servo_target_rate_samples`

Plus route retains: `distance`, `horizontal_speed`, `body_height`.

| Gait | Role | Speed | Direction | Case | Limiting mechanism | Status |
| --- | --- | --- | --- | --- | --- | --- |
| TRIPOD | Steady joint-rate | 0.20 m/s | +X | `forward_walk` | `workspace_reach` (L1) | **Mapped** |
| TRIPOD | Steady joint-rate | 0.20 m/s | −X | `reverse_walk` | `workspace_reach` (L3) | **Mapped** |

Evidence (2026-12-02 Europe/London, rebuilt `test_physics_sim_walk_distance`):
both cases PASS; peak target rate 7.479983 rad/s on all three joint types;
`above_no_load_samples` = 0 / 43200. Limiting **leg** from workspace-hit
argmax: forward L1 (5), reverse L3 (1). Focused screen:

```bash
python3 scripts/list_gait_operating_envelopes.py --screen tripod-joint-rate
cd hexapod-server
cmake --build --preset tests -j2 --target test_physics_sim_walk_distance
HEXAPOD_WALK_TEST_CASE=forward_walk ./build-tests/test_physics_sim_walk_distance \
  --sim ../hexapod-physics-sim/build/hexapod-physics-sim --emit-metrics-json
HEXAPOD_WALK_TEST_CASE=reverse_walk ./build-tests/test_physics_sim_walk_distance \
  --sim ../hexapod-physics-sim/build/hexapod-physics-sim --emit-metrics-json
```

## Strafe-axis expansion (TRIPOD ±Y)

Default-supported TRIPOD lateral travel at 0.05 m/s via motion_performance
compass cases (body-frame heading ±π/2). Named retains
(`TRIPOD_STRAFE_ENVELOPE_RETAINS`):

- `max_commanded_tracking_error_m`
- `max_contact_anchor_max_drift_m`
- `max_contact_tracking_error_m`
- `min_fk_foot_tip_world_z_m`
- `fault_free`

| Gait | Role | Speed | Direction | Heading | Case | Limiting mechanism | Status |
| --- | --- | --- | --- | --- | --- | --- | --- |
| TRIPOD | Strafe +Y | 0.05 m/s | +Y | +π/2 | `compass_strafe_left` | `lateral_tracking_and_clearance` | **Mapped** |
| TRIPOD | Strafe −Y | 0.05 m/s | −Y | −π/2 | `compass_strafe_right` | same | **Mapped** |

Evidence (2026-12-02 Europe/London, `--profile full`): both PASS under lateral
gate profile; progress along command ≈ 0.24–0.25 m; FK tip Z ≥ 0.017 m.
Limiting **leg** unset. Higher-speed strafe remains open. Focused screen:

```bash
python3 scripts/list_gait_operating_envelopes.py --screen tripod-strafe
cd hexapod-server
cmake --build --preset tests -j2 --target test_motion_performance_suite
./build-tests/test_motion_performance_suite \
  --sim ../hexapod-physics-sim/build/hexapod-physics-sim \
  --profile full --case compass_strafe_left --emit-metrics-json
./build-tests/test_motion_performance_suite \
  --sim ../hexapod-physics-sim/build/hexapod-physics-sim \
  --profile full --case compass_strafe_right --emit-metrics-json
```

## Strafe-axis expansion (WAVE ±Y)

Default-supported WAVE lateral travel at 0.05 m/s via motion_performance
compass cases (body-frame heading ±π/2). Complements WAVE slow/height seeds.
Named retains (`WAVE_STRAFE_ENVELOPE_RETAINS`):

- `max_commanded_tracking_error_m`
- `max_contact_anchor_max_drift_m`
- `max_contact_tracking_error_m`
- `min_fk_foot_tip_world_z_m`
- `fault_free`

| Gait | Role | Speed | Direction | Heading | Case | Limiting mechanism | Status |
| --- | --- | --- | --- | --- | --- | --- | --- |
| WAVE | Strafe +Y | 0.05 m/s | +Y | +π/2 | `compass_wave_strafe_left` | `lateral_tracking_and_clearance` | **Mapped** |
| WAVE | Strafe −Y | 0.05 m/s | −Y | −π/2 | `compass_wave_strafe_right` | same | **Mapped** |

Evidence (2026-12-03 Europe/London, `--profile full`): both PASS under the
lateral gate profile; progress along command ≈ 0.20–0.23 m; FK tip Z ≥
0.016 m. Limiting **leg** unset. Higher-speed WAVE strafe remains open.
Focused screen:

```bash
python3 scripts/list_gait_operating_envelopes.py --screen wave-strafe
cd hexapod-server
cmake --build --preset tests -j2 --target test_motion_performance_suite
./build-tests/test_motion_performance_suite \
  --sim ../hexapod-physics-sim/build/hexapod-physics-sim \
  --profile full --case compass_wave_strafe_left --emit-metrics-json
./build-tests/test_motion_performance_suite \
  --sim ../hexapod-physics-sim/build/hexapod-physics-sim \
  --profile full --case compass_wave_strafe_right --emit-metrics-json
```

## Diagonal-axis expansion (TRIPOD ±π/4)

Default-supported TRIPOD forward-diagonal travel at 0.05 m/s via
motion_performance compass cases (body-frame heading ±π/4). Shares the
lateral/diagonal gate profile with ±Y strafe. Named retains
(`TRIPOD_DIAGONAL_ENVELOPE_RETAINS`):

- `max_commanded_tracking_error_m`
- `max_contact_anchor_max_drift_m`
- `max_contact_tracking_error_m`
- `min_fk_foot_tip_world_z_m`
- `fault_free`

| Gait | Role | Speed | Direction | Heading | Case | Limiting mechanism | Status |
| --- | --- | --- | --- | --- | --- | --- | --- |
| TRIPOD | Diagonal +X+Y | 0.05 m/s | +X+Y | +π/4 | `compass_diag_fwd_left` | `lateral_tracking_and_clearance` | **Mapped** |
| TRIPOD | Diagonal +X−Y | 0.05 m/s | +X−Y | −π/4 | `compass_diag_fwd_right` | same | **Mapped** |

Evidence (2026-12-03 Europe/London, `--profile full`): both PASS under the
lateral gate profile; progress along command ≈ 0.23–0.24 m; FK tip Z ≥
0.017 m. Limiting **leg** unset. WAVE/RIPPLE diagonal remain open. Focused
screen:

```bash
python3 scripts/list_gait_operating_envelopes.py --screen tripod-diagonal
cd hexapod-server
cmake --build --preset tests -j2 --target test_motion_performance_suite
./build-tests/test_motion_performance_suite \
  --sim ../hexapod-physics-sim/build/hexapod-physics-sim \
  --profile full --case compass_diag_fwd_left --emit-metrics-json
./build-tests/test_motion_performance_suite \
  --sim ../hexapod-physics-sim/build/hexapod-physics-sim \
  --profile full --case compass_diag_fwd_right --emit-metrics-json
```

## Reverse-diagonal expansion (TRIPOD ±3π/4)

Default-supported TRIPOD reverse-diagonal travel at 0.05 m/s via
motion_performance compass cases (body-frame heading ±3π/4). Sibling of
forward-diagonal; same lateral/diagonal gate profile. Named retains
(`TRIPOD_REVERSE_DIAGONAL_ENVELOPE_RETAINS`):

- `max_commanded_tracking_error_m`
- `max_contact_anchor_max_drift_m`
- `max_contact_tracking_error_m`
- `min_fk_foot_tip_world_z_m`
- `fault_free`

| Gait | Role | Speed | Direction | Heading | Case | Limiting mechanism | Status |
| --- | --- | --- | --- | --- | --- | --- | --- |
| TRIPOD | Diagonal −X+Y | 0.05 m/s | −X+Y | +3π/4 | `compass_diag_rev_left` | `lateral_tracking_and_clearance` | **Mapped** |
| TRIPOD | Diagonal −X−Y | 0.05 m/s | −X−Y | −3π/4 | `compass_diag_rev_right` | same | **Mapped** |

Evidence (2026-12-03 Europe/London, `--profile full`): both PASS under the
lateral gate profile; progress along command ≈ 0.23–0.24 m; FK tip Z ≥
0.017 m. Limiting **leg** unset. Higher-speed / WAVE / RIPPLE diagonal
remain open. Focused screen:

```bash
python3 scripts/list_gait_operating_envelopes.py --screen tripod-reverse-diagonal
cd hexapod-server
cmake --build --preset tests -j2 --target test_motion_performance_suite
./build-tests/test_motion_performance_suite \
  --sim ../hexapod-physics-sim/build/hexapod-physics-sim \
  --profile full --case compass_diag_rev_left --emit-metrics-json
./build-tests/test_motion_performance_suite \
  --sim ../hexapod-physics-sim/build/hexapod-physics-sim \
  --profile full --case compass_diag_rev_right --emit-metrics-json
```

## RIPPLE fixed-gait slow seed

First fixed-gait RIPPLE operating point (not a mixed transition). Uses
`motion_performance` `gait_compare_ripple` at 0.06 m/s +X, height 0.14 m.
Named retains (`RIPPLE_SLOW_ENVELOPE_RETAINS`):

- `max_commanded_tracking_error_m`
- `max_contact_anchor_max_drift_m`
- `max_contact_tracking_error_m`
- `min_fk_foot_tip_world_z_m`
- `fault_free`

| Gait | Role | Speed | Direction | Height | Case | Limiting mechanism | Status |
| --- | --- | --- | --- | --- | --- | --- | --- |
| RIPPLE | Slow travel | 0.06 m/s | +X | 0.14 m | `gait_compare_ripple` | `forward_tracking_and_clearance` | **Seed** |

Evidence (2026-12-02 Europe/London, `--profile full`): PASS under forward_like
gates; net ≈ 0.27 m; progress along command ≈ 0.27 m; FK tip Z ≥ 0.017 m.
Limiting **leg** unset. Focused screen:

```bash
python3 scripts/list_gait_operating_envelopes.py --screen ripple-slow
cd hexapod-server
cmake --build --preset tests -j2 --target test_motion_performance_suite
./build-tests/test_motion_performance_suite \
  --sim ../hexapod-physics-sim/build/hexapod-physics-sim \
  --profile full --case gait_compare_ripple --emit-metrics-json
```

## RIPPLE fixed-gait breadth (reverse + ±Y)

Direction expansion beyond the slow +X seed. Fixed-gait only — **not** a
default profile or automatic-transition claim. Named retains
(`RIPPLE_BREADTH_ENVELOPE_RETAINS`) match the slow seed / TRIPOD strafe set:

- `max_commanded_tracking_error_m`
- `max_contact_anchor_max_drift_m`
- `max_contact_tracking_error_m`
- `min_fk_foot_tip_world_z_m`
- `fault_free`

| Gait | Role | Speed | Direction | Heading | Case | Limiting mechanism | Status |
| --- | --- | --- | --- | --- | --- | --- | --- |
| RIPPLE | Slow reverse | 0.06 m/s | −X | π | `compass_ripple_backward` | `forward_tracking_and_clearance` | **Mapped** |
| RIPPLE | Strafe +Y | 0.05 m/s | +Y | +π/2 | `compass_ripple_strafe_left` | `lateral_tracking_and_clearance` | **Mapped** |
| RIPPLE | Strafe −Y | 0.05 m/s | −Y | −π/2 | `compass_ripple_strafe_right` | same | **Mapped** |

Evidence (2026-12-03 Europe/London, `--profile full`): all three PASS.
Reverse progress along command ≈ 0.35 m (forward_like); strafe ≈ 0.22–0.25 m
(lateral); FK tip Z ≥ 0.017 m. Limiting **leg** unset. Focused screen:

```bash
python3 scripts/list_gait_operating_envelopes.py --screen ripple-breadth
cd hexapod-server
cmake --build --preset tests -j2 --target test_motion_performance_suite
./build-tests/test_motion_performance_suite \
  --sim ../hexapod-physics-sim/build/hexapod-physics-sim \
  --profile full --case compass_ripple_backward --emit-metrics-json
./build-tests/test_motion_performance_suite \
  --sim ../hexapod-physics-sim/build/hexapod-physics-sim \
  --profile full --case compass_ripple_strafe_left --emit-metrics-json
./build-tests/test_motion_performance_suite \
  --sim ../hexapod-physics-sim/build/hexapod-physics-sim \
  --profile full --case compass_ripple_strafe_right --emit-metrics-json
```

## RIPPLE yaw + diagonal (fixed-gait)

Beyond reverse/strafe: spot ±yaw via regression and compass diagonals via
motion_performance. Still **not** a default or automatic-transition claim.

Diagonal retains (`RIPPLE_DIAGONAL_ENVELOPE_RETAINS`): tracking / clearance /
fault-free (lateral gate profile). Yaw retains
(`RIPPLE_YAW_ENVELOPE_RETAINS`): same as TRIPOD `turn_in_place`.

| Gait | Role | Speed / Yaw | Direction | Case | Status |
| --- | --- | --- | --- | --- | --- |
| RIPPLE | Diagonal +X+Y | 0.05 m/s | +π/4 | `compass_ripple_diag_fwd_left` | **Mapped** |
| RIPPLE | Diagonal +X−Y | 0.05 m/s | −π/4 | `compass_ripple_diag_fwd_right` | **Mapped** |
| RIPPLE | Diagonal −X+Y | 0.05 m/s | +3π/4 | `compass_ripple_diag_rev_left` | **Mapped** |
| RIPPLE | Diagonal −X−Y | 0.05 m/s | −3π/4 | `compass_ripple_diag_rev_right` | **Mapped** |
| RIPPLE | Spot +yaw | +0.45 rad/s | spot | `ripple_turn_in_place` | **Mapped** |
| RIPPLE | Spot −yaw | −0.45 rad/s | spot | `ripple_turn_in_place_negative` | **Mapped** |

Evidence (2026-12-03 Europe/London): all six PASS. Diagonals: progress ≈
0.21–0.30 m, FK tip Z ≥ 0.016 m (lateral gates). Spot yaw: both directions
PASS under turn_in_place retains (fault-free). Limiting **leg** unset.
Higher-speed and automatic transitions remain open. Focused screen:

```bash
python3 scripts/list_gait_operating_envelopes.py --screen ripple-yaw-diagonal
```

## Governor refusal boundaries

Intentional commands outside the supported envelope, scored for soft
attenuation vs hard freshness refusal (regression suite).

Soft attenuation retains (`GOVERNOR_REFUSAL_ATTENUATION_RETAINS`):
`min_command_scale` (< 0.95), `min_cadence_scale` (< 0.97),
`max_governed_speed_mps` (> 0.01), `stride_count` (≥ 2), `fault_free`.

Hard timeout retains (`GOVERNOR_REFUSAL_TIMEOUT_RETAINS`):
`COMMAND_TIMEOUT`, `SAFE_IDLE`, `first_fault_step`, post-fault path/disp caps.

| Gait | Role | Demand | Case | Limiting mechanism | Status |
| --- | --- | --- | --- | --- | --- |
| TRIPOD | Outside-envelope attenuation | 0.28 m/s, heading 0.24 | `aggressive_governor` | `command_and_cadence_scale` | **Mapped** |
| TRIPOD | Freshness refusal | stale intent | `command_timeout_fallback` | `intent_freshness_timeout` | **Mapped** |

Evidence (2026-12-02 Europe/London): `aggressive_governor` PASS (min_scale ≈
0.65, min_cadence ≈ 0.85, fault-free); `command_timeout_fallback` PASS
(`COMMAND_TIMEOUT` @ step 332 → SAFE_IDLE). Broader hard speed-cap / explicit
reject telemetry rows remain thin. Focused screen:

```bash
python3 scripts/list_gait_operating_envelopes.py --screen governor-refusal
cd hexapod-server
cmake --build --preset tests -j2 --target test_locomotion_regression_suite
./build-tests/test_locomotion_regression_suite \
  --sim ../hexapod-physics-sim/build/hexapod-physics-sim --case aggressive_governor
./build-tests/test_locomotion_regression_suite \
  --sim ../hexapod-physics-sim/build/hexapod-physics-sim --case command_timeout_fallback
```

## Coverage vs §3 axes

| Axis | WAVE | TRIPOD | RIPPLE |
| --- | --- | --- | --- |
| Speed | Slow 0.05 m/s seed; no stepped speed ladder | Slow 0.06, steady 0.08, 0.20 mapped with joint-rate retains | Slow 0.06 m/s forward/reverse; strafe 0.05; not default |
| Direction | Diagonal / reverse as handoff interruptions; ±Y strafe mapped @ 0.05 | Forward + reverse + ±Y strafe + forward-diagonal (±π/4) + reverse-diagonal (±3π/4) mapped | Forward/reverse/strafe + diagonals (fwd ±π/4, rev ±3π/4); mixed transition inventory |
| Yaw | Contention / opening cases exist; not a fixed-gait yaw envelope | Spot ±0.45 rad/s mapped (`turn_in_place` / `_negative`) | Spot ±0.45 rad/s mapped (`ripple_turn_in_place` / `_negative`) |
| Cadence | Scheduler default (not independent) | Default ~0.79 Hz at 0.20 m/s ±X mapped; governor-scaled boundary; plant independent Hz sweep blocked (host substitute) | Scheduler default on slow seed |
| Body height | Ladder 0.110 / 0.120 / 0.140 / 0.155 mapped with named retains | Mostly 0.14 m plant; walk_distance uses config height | 0.14 m on slow seed |
| Boundary | — | Soft attenuation + freshness hard-stop mapped | — |

## Limiting-leg retains

Roadmap §3 asks for both limiting leg and mechanism. Evidence-backed rows
today are the TRIPOD 0.20 m/s walk_distance cases. Named retains
(`LIMITING_LEG_ENVELOPE_RETAINS`):

- `limiting_leg_by_workspace_hits` / `limiting_leg_name_by_workspace_hits`
- `loaded_stance_workspace_limited_samples`
- `loaded_stance_slew_limited_samples`
- `loaded_stance_stroke_limited_samples`
- `workspace_hit_reach_samples`

Leg index order (protocol `LegID`): R3, L3, R2, L2, R1, L1.

| Case | Limiting leg | Mechanism | Workspace-limited peak |
| --- | --- | --- | --- |
| `forward_walk` | L1 (5) | `workspace_reach` | 1152 hits |
| `reverse_walk` | L3 (1) | `workspace_reach` | 1163 hits |

walk_distance JSON now emits the per-leg limited-sample arrays and the
workspace-hit limiting leg. Other envelope points still leave
`limiting_leg` unset. Focused screen:

```bash
python3 scripts/list_gait_operating_envelopes.py --screen limiting-leg
```

## Cadence operating points

Roadmap §3 lists cadence as an axis. Default-supported cadence is
**speed-coupled** through the scheduler law (no independent stride-rate
knob in the harnesses yet). This slice records observed operating points
at already-mapped default conditions and the governor-scaled boundary.

Named retains:

- Default (`CADENCE_DEFAULT_ENVELOPE_RETAINS`): `mean_gait_frequency_hz`,
  `mean_governor_cadence_scale` (walk_distance JSON emit)
- Governor (`CADENCE_GOVERNOR_ENVELOPE_RETAINS`): `min_cadence_scale`,
  `min_command_scale`, `stride_count`, `fault_free`

| Case | Kind | Speed | Observed cadence retain | Status |
| --- | --- | --- | --- | --- |
| `forward_walk` | scheduler_default | 0.20 m/s +X | mean gait ≈ 0.790 Hz; mean cadence_scale ≈ 0.911 | **Mapped** |
| `reverse_walk` | scheduler_default | 0.20 m/s −X | mean gait ≈ 0.790 Hz; mean cadence_scale ≈ 0.911 | **Mapped** |
| `aggressive_governor` | governor_scaled | 0.28 m/s oblique | min_cadence_scale ≈ 0.850 | **Mapped** |

Evidence (2026-12-02 Europe/London): prior PASS walk_distance / regression
outputs. Focused screen:

```bash
python3 scripts/list_gait_operating_envelopes.py --screen cadence
```

### Independent cadence sweep (blocked + host substitute)

A true plant sweep at **fixed achieved speed / varied Hz** needs a new control
knob. Today:

- Open-loop stride frequency comes from the speed-coupled gait law
  (`buildTargetUnifiedGait`); there is no Hz config/env override.
- Live `governor.cadence_scale` is severity-tied and co-moves with
  `command_scale`, so holding achieved body speed while changing Hz is not
  possible without new controls.

`INDEPENDENT_CADENCE_SWEEP_BLOCKER` records that. Smallest safe substitute:
host `GaitScheduler` probe forcing `cadence_scale` at fixed **requested**
0.20 m/s +X (`test_gait_params` / `independent_cadence_host_sweep`):

| Forced `cadence_scale` | `stride_phase_rate_hz` | Status |
| --- | --- | --- |
| 1.00 | 0.966 | Inventory substitute |
| 0.85 | 0.821 | Inventory substitute |
| 0.60 | 0.579 | Inventory substitute |

This is **not** a live plant envelope admit. Focused screen:

```bash
python3 scripts/list_gait_operating_envelopes.py --screen independent-cadence
cd hexapod-server
cmake --build --preset tests -j2 --target test_gait_params
./build-tests/test_gait_params
```

## Explicit gaps (next axes)

1. **Plant independent cadence** — blocked pending an explicit Hz override
   (or decoupled cadence_scale) that leaves planar speed unchanged; host
   substitute only today.
2. **Higher-speed strafe** — TRIPOD/WAVE/RIPPLE ±Y and TRIPOD diagonals
   mapped only at 0.05 m/s compass cases.
3. **RIPPLE remaining** — higher-speed and automatic-transition claims
   remain open; still not a default profile.
4. **Limiting-leg coverage** — only TRIPOD 0.20 m/s forward/reverse set a leg;
   yaw/strafe/height/WAVE/RIPPLE still route-level only.
5. **Broader refusal catalogue** — hard speed caps and explicit reject
   telemetry beyond soft scale / timeout remain thin.
6. **Release-ready default profile table** — observation stubs exist (below);
   they are **not** a promoted release profile.

## Named default profile + rollback stubs (observation-only)

These stubs name a candidate supported configuration and a rollback pointer
from the current envelope inventory. They do **not** flip defaults, promote
flags, or claim release readiness.

### Candidate — `level_floor_sim_candidate_v0`

| Field | Value |
| --- | --- |
| Primary gait | TRIPOD |
| Secondary gait | WAVE |
| RIPPLE | Fixed-gait forward/reverse/strafe/diagonal/spot-yaw mapped (not default) |
| Body height | 0.14 m nominal; WAVE ladder 0.110–0.155 m |
| Cadence | Scheduler default (speed-coupled) |
| TRIPOD forward | Nominal 0.08 m/s seed; upper mapped 0.20 m/s |
| TRIPOD reverse | Upper mapped 0.20 m/s |
| TRIPOD strafe | ±Y at 0.05 m/s |
| TRIPOD diagonal | ±π/4 (fwd) and ±3π/4 (rev) at 0.05 m/s |
| TRIPOD spot yaw | ±0.45 rad/s |
| WAVE slow | 0.05 m/s |
| WAVE strafe | ±Y at 0.05 m/s |
| Rollback pointer | `level_floor_sim_rollback_v0` |

Known limits (summary): independent plant Hz blocked; RIPPLE fixed-gait
breadth mapped but not default/auto; limiting-leg only on TRIPOD 0.20 m/s
±X; strafe/diagonal (fwd+rev) only at 0.05 m/s; outside envelope = soft
attenuation + freshness hard-stop; 0.20 m/s is upper mapped not nominal.

### Rollback — `level_floor_sim_rollback_v0`

| Field | Value |
| --- | --- |
| Primary gait | WAVE |
| Secondary gait | TRIPOD |
| RIPPLE | Excluded |
| Body height | 0.14 m only |
| WAVE slow | 0.05 m/s |
| TRIPOD forward max | 0.06 m/s |
| Strafe / spot yaw | Excluded |

Focused screen:

```bash
python3 scripts/list_gait_operating_envelopes.py --screen default-profile
```

## §3 readiness vs default profile table

**Release profile table: not ready** (`default_profile_table_ready: false`).
Observation stubs are published (`default_profile_stub_published: true`) with
known limits and a rollback pointer; defaults remain off.

**§3 may pause for §5 capacity work** (`section3_pause_for_section5_ok: true`).
Remaining §3 depth (plant independent cadence knob, RIPPLE breadth,
limiting-leg expansion) can stay deferred while capacity/progress work uses
the candidate stub as an observation baseline.

## Relation to §2 catalogue

[QUALIFICATION_CATALOGUE.md](QUALIFICATION_CATALOGUE.md) stages *screens*.
This document stages *operating points* per gait. Prefer the qualification
catalogue for which screen to run; prefer this table when choosing a default
profile or expanding one envelope axis.
