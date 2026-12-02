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
| WAVE | Slow travel + clearance | 0.05 m/s | +X | 0 | scheduler default | 0.14 m | `test_physics_sim_wave_slow_walk_foot_clearance` | Foot tip ≥ ground; contact loss in swing; body undershoot ≤ limit | **Seed** |
| WAVE | Recovery / interruption | scenario | diagonal / stop / reverse | 0 | scenario | ~0.12 m | qualify `BATCH5_ROUTE_MATRIX` stop/reverse (+ measured-handoff stack, opt-in) | Clearance, penetration, progress ≥70%, interruption ownership | **Seed** (handoff) |
| TRIPOD | Steady forward | 0.08 m/s | +X | 0 | scheduler default | 0.14 m | regression `steady_forward_walk` | Fault/holds/strides/tilt retain | **Seed** |
| TRIPOD | Slow forward clearance | 0.06 m/s | +X | 0 | scheduler default | 0.14 m | `test_physics_sim_slow_fwd_walk_foot_clearance` | Clearance, contact loss, body undershoot | **Seed** |
| TRIPOD | Steady-travel speed probe | 0.20 m/s | +X | 0 | scheduler default | config height | `test_physics_sim_walk_distance` forward | Distance / speed / height metrics | **Seed** (probe) |

## Direction-axis expansion (this slice)

Cheapest closed expansion beyond forward-only for TRIPOD steady travel:

| Gait | Role | Speed | Direction | Yaw | Height | Harness / case | Status |
| --- | --- | --- | --- | --- | --- | --- | --- |
| TRIPOD | Steady reverse | 0.20 m/s | heading π (−X) | 0 | config height | `test_physics_sim_walk_distance` reverse | **Mapped** (existing; now envelope-catalogued) |

WAVE airborne reverse remains under the BATCH5 interruption seed above, not
as a sustained reverse envelope.

## Coverage vs §3 axes

| Axis | WAVE | TRIPOD | RIPPLE |
| --- | --- | --- | --- |
| Speed | Slow 0.05 m/s seed; no stepped speed ladder | Slow 0.06, steady 0.08, probe 0.20; no joint-rate margin table yet | Only mixed in `gait_transition_stability` (~0.05 m/s) |
| Direction | Diagonal / reverse as handoff interruptions | Forward + reverse mapped; strafes absent | Oblique snippet in transition case only |
| Yaw | Contention / opening cases exist; not a fixed-gait yaw envelope | `turn_in_place` 0.45 rad/s; mixed yaw probe | Transition snippet only |
| Cadence | Not an independent axis (scheduler default) | Same | Same |
| Body height | Qualify height rise/level/fall / raised supports | Mostly 0.14 m plant; walk_distance uses config height | Same plant as transition case |

## Explicit gaps (next axes)

1. **Cadence** — no harness varies stride rate independently of speed.
2. **Strafe (±Y)** — not a first-class envelope row for any gait.
3. **RIPPLE fixed-gait envelope** — only appears inside mixed transitions;
   needs its own slow/steady points before degraded-mode claims.
4. **Limiting leg / mechanism** — not retained per envelope point in
   `summary.json` / physics metrics as a catalogue field.
5. **Governor refusal outside envelope** — intentional command refusals are
   not catalogued as envelope boundary rows.

Recommended next axis after this scaffold: **TRIPOD yaw** as a fixed-gait
envelope point (reuse `turn_in_place` / walk_distance turn metrics and add
margin columns), or a **WAVE height** ladder from existing qualify height
cases once retain fields are named.

## Relation to §2 catalogue

[QUALIFICATION_CATALOGUE.md](QUALIFICATION_CATALOGUE.md) stages *screens*.
This document stages *operating points* per gait. Prefer the qualification
catalogue for which screen to run; prefer this table when choosing a default
profile or expanding one envelope axis.
