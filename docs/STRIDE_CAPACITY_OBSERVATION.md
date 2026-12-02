# Stride / capacity observation (§5)

Observation-only inventory for
[LOCOMOTION_ROADMAP §5](LOCOMOTION_ROADMAP.md#5-improve-stride-speed-and-endurance-within-the-envelope)
and the longer
[progress / capacity campaign](LOCOMOTION_PROGRESS_CAPACITY_CAMPAIGN.md).
Defaults stay off. Physical work remains deferred. This document does **not**
promote interventions or flip runtime flags.

List the machine-readable catalogue from the repository root:

```bash
python3 scripts/list_stride_capacity_observation.py
python3 scripts/list_stride_capacity_observation.py --json
python3 scripts/list_stride_capacity_observation.py --category useful_stroke
python3 scripts/list_stride_capacity_observation.py --screen walk_distance_forward_metrics
```

## Goal of this slice

Map §5.1 accounting categories (commanded vs useful stroke, unload/wait/slip/
settle, limiting leg / joint) onto **existing** harness fields and opt-in
traces, and emit a few stroke fields that were already computed but only
printed to the console.

## Accounting map

| Category | Status | Primary surface |
| --- | --- | --- |
| Commanded stroke | Available | `mean_loaded_stance_latched_length_m`, commanded / pre-slew sweep |
| Useful stroke | Available | `mean_loaded_stance_used_length_m`, measured sweep (per-sample mean) |
| Slip | Available | world slip, tracking error, post-clamp distortion |
| Unload / wait / settle | Partial | liftoff delay, hold-stance samples, planned-swing contact |
| Limiting leg / mechanism | Available | workspace / slew / stroke hit arrays + workspace argmax |
| Limiting joint rate | Partial | target-rate peaks (joint-type); measured rate/torque opt-in |
| Torque headroom | Opt-in | `HEXAPOD_PROXIMAL_TRACE_SERVO_CAPACITY=1` + `analyze_locomotion_capacity.py` |
| Completed-stride events | Opt-in | `HEXAPOD_WALK_CAPACITY_TRACE=1` + `analyze_swing_liftoff.py` |

Leg index order (protocol `LegID`): R3, L3, R2, L2, R1, L1.

## Walk-distance metrics hooks

`test_physics_sim_walk_distance --emit-metrics-json` now includes the stroke
accounting arrays above (latched / used length, pre-slew sweep, post-clamp
distortion, hold samples) alongside the previously emitted slip / limit /
cadence fields.

Against the §3 candidate profile screens:

```bash
cd hexapod-server
cmake --build --preset tests -j2 --target test_physics_sim_walk_distance
HEXAPOD_WALK_TEST_CASE=forward_walk \
  ./build-tests/test_physics_sim_walk_distance \
  --sim ../hexapod-physics-sim/build/hexapod-physics-sim --emit-metrics-json
HEXAPOD_WALK_TEST_CASE=reverse_walk \
  ./build-tests/test_physics_sim_walk_distance \
  --sim ../hexapod-physics-sim/build/hexapod-physics-sim --emit-metrics-json
```

## Opt-in deeper traces (unchanged defaults)

See the campaign doc for full recipes. Short pointers:

- Reach / phase / joint target: `HEXAPOD_WALK_CAPACITY_TRACE=1`
- Motor torque envelope: `HEXAPOD_PROXIMAL_TRACE_SERVO_CAPACITY=1` +
  `scripts/analyze_locomotion_capacity.py`
- Foothold boundary: `HEXAPOD_FOOTHOLD_REACH_TRACE=1` +
  `scripts/analyze_foothold_reach.py`

## Gaps (next §5 slices)

1. **Completed-stride table** — fuse liftoff→touchdown into one row of
   commanded stroke, useful propulsion, lateral waste, and
   unload/wait/slip/settle times.
2. **Per-leg limiting joint** — map rate/torque saturation to a leg joint id.
3. **Physical supply** — deferred with physical work.

Recommended next slice: completed-stride table from the capacity trace.
