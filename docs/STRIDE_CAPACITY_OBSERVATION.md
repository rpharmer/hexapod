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
| Limiting joint rate | Partial | target-rate peaks (joint-type); per-stride measured/torque join opt-in |
| Torque headroom | Opt-in available | `HEXAPOD_PROXIMAL_TRACE_SERVO_CAPACITY=1` (+ stride join / whole-run analyzer) |
| Completed-stride events | Opt-in available | `HEXAPOD_WALK_CAPACITY_TRACE=1` + `analyze_completed_strides.py` |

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

## Completed-stride table

Fuse each planned-stance interval with the following swing up to the next
planned stance. Observation-only; requires the opt-in capacity trace.

```bash
# Fixture (host, no sim; includes servo-capacity join samples):
python3 scripts/analyze_completed_strides.py --summary-only \
  < hexapod-server/tests/fixtures/walk_capacity_trace_completed_strides.jsonl

# Live (defaults remain off; flags are opt-in):
cd hexapod-server
cmake --build --preset tests -j2 --target test_physics_sim_walk_distance
HEXAPOD_WALK_CAPACITY_TRACE=1 HEXAPOD_WALK_TEST_CASE=forward_walk \
  ./build-tests/test_physics_sim_walk_distance \
  --sim ../hexapod-physics-sim/build/hexapod-physics-sim \
  --emit-metrics-json 2>/tmp/walk_capacity_trace.jsonl
python3 ../scripts/analyze_completed_strides.py --summary-only \
  </tmp/walk_capacity_trace.jsonl
```

Per completed stride the analyzer reports commanded vs measured XY stroke,
propulsion / lateral components, useful/commanded ratio, unload / hold /
settle times, mean tracking error, workspace-hit fraction, and peak measured
joint rate (rate-based `limiting_joint_name`). Early-swing first-quarter
census remains `scripts/analyze_swing_liftoff.py`.

Example short `forward_walk` observation (step limit 600, 2026-12-02
Europe/London): 15 completed strides; mean commanded XY stroke ≈ 50 mm,
mean propulsion ≈ 37 mm, useful/commanded ≈ 0.95, mean unload ≈ 30 ms,
mean workspace-hit fraction ≈ 0.47. Snapshot:
[completed-stride-table-forward-walk-20261202.json](contact-snapshots/completed-stride-table-forward-walk-20261202.json).

## Servo-capacity limiting-joint join

When the same stderr stream also carries
`HEXAPOD_PROXIMAL_TRACE_SERVO_CAPACITY=1` samples inside a
`walk_capacity_window`, `analyze_completed_strides.py` joins each stride to
that leg's torque envelope by integrated window time (half-open
`[stance_start_time_s, touchdown_time_s)` so consecutive strides do not
double-count the shared boundary). Forward child stderr with
`HEXAPOD_WALK_TEST_CHILD_STDIO=1` so the physics-sim motor records appear
in the captured stream.

```bash
HEXAPOD_WALK_CAPACITY_TRACE=1 HEXAPOD_PROXIMAL_TRACE_SERVO_CAPACITY=1 \
  HEXAPOD_WALK_TEST_CHILD_STDIO=1 HEXAPOD_WALK_TEST_CASE=forward_walk \
  ./build-tests/test_physics_sim_walk_distance \
  --sim ../hexapod-physics-sim/build/hexapod-physics-sim \
  --emit-metrics-json 2>/tmp/walk_stride_servo_join.jsonl
python3 ../scripts/analyze_completed_strides.py --summary-only \
  </tmp/walk_stride_servo_join.jsonl
```

Per joined stride:

- `peak_requested_over_available` and per-joint peaks
- `torque_saturation_fraction` / `saturated_samples_by_joint`
- `torque_limiting_joint_name` — saturation count first, else peak utilization
- rate-based `limiting_joint_name` stays independent (walk_capacity_trace)

Whole-run envelope checks remain `scripts/analyze_locomotion_capacity.py`.
Fixture expects femur util-limit on stride 0 and tibia saturation on stride 1.

Example short `forward_walk` join (step limit 600, 2026-12-02
Europe/London): 15/15 strides joined; 0 torque saturations; peak
`|requested|/available` ≈ 0.57; torque-limiting joint mode = coxa
(rate-limiting mode stayed tibia-heavy). Snapshot:
[stride-servo-capacity-join-forward-walk-20261202.json](contact-snapshots/stride-servo-capacity-join-forward-walk-20261202.json).

## Actual-contact boundary strides

`--boundary actual_contact` rebuilds the table from debounced contact runs
instead of `planned_stance`. Default signal is `raw_contact`; short opposite
runs below `--min-airborne-samples` (default 3) / `--min-contact-samples`
(default 2) are treated as chatter and absorbed. Unload delay is zero by
definition (liftoff *is* confirmed loss of contact). Settle still measures
raw touchdown → first `fused_load`.

```bash
# Fixture / host:
python3 scripts/analyze_completed_strides.py --boundary actual_contact \
  < hexapod-server/tests/fixtures/walk_capacity_trace_completed_strides.jsonl
python3 scripts/analyze_completed_strides.py --boundary compare --summary-only \
  < hexapod-server/tests/fixtures/walk_capacity_trace_completed_strides.jsonl

# Live compare (defaults remain off):
HEXAPOD_WALK_CAPACITY_TRACE=1 HEXAPOD_WALK_TEST_CASE=forward_walk \
  ./build-tests/test_physics_sim_walk_distance \
  --sim ../hexapod-physics-sim/build/hexapod-physics-sim \
  --emit-metrics-json 2>/tmp/walk_capacity_trace.jsonl
python3 ../scripts/analyze_completed_strides.py --boundary compare --summary-only \
  </tmp/walk_capacity_trace.jsonl
```

Example short `forward_walk` compare (step limit 600, 2026-12-02
Europe/London): planned 15 strides vs debounced actual-contact 18; actual
stances keep a high `planned_stance_fraction` while absorbing brief contact
flickers. Snapshot:
[stride-boundary-compare-forward-walk-20261202.json](contact-snapshots/stride-boundary-compare-forward-walk-20261202.json).

## Limiter ranking → first sim-only intervention

Rank **limit-time** first (workspace / hold / unload / settle / slew / stroke),
with lost-stroke as a secondary board. Physical supply is deferred and excluded.

```bash
# From a completed-stride snapshot or analyzer JSON:
python3 scripts/rank_stride_limiters.py \
  docs/contact-snapshots/completed-stride-table-forward-walk-20261202.json

# Or pipe walk_distance --emit-metrics-json / combined objects on stdin.
```

Short `forward_walk` evidence (step limit 600, 2026-12-02 Europe/London):

| Rank (limit-time) | Limiter | Share |
| --- | --- | --- |
| 1 | workspace_reach (L1) | ≈ 55% of loaded-stance samples |
| 2 | hold_wait | ≈ 9% |
| 3 | stroke_clamp | ≈ 6% |
| 4 | unload_delay | ≈ 3% |
| — | torque saturation | 0 (sim util peak ≈ 0.57) |

Snapshot:
[stride-limiter-ranking-forward-walk-20261202.json](contact-snapshots/stride-limiter-ranking-forward-walk-20261202.json).

### Candidate — `tripod_forward_workspace_stance_shift_v0`

Matches §5.2 (“recover useful stroke when reach runs out”) using the existing
default-off screen:

```bash
HEXAPOD_NOMINAL_STANCE_SHIFT_SCREEN=1 HEXAPOD_WALK_CAPACITY_TRACE=1 \
  HEXAPOD_WALK_TEST_CASE=forward_walk HEXAPOD_WALK_TEST_STEP_LIMIT=600 \
  ./build-tests/test_physics_sim_walk_distance \
  --sim ../hexapod-physics-sim/build/hexapod-physics-sim --emit-metrics-json
```

Short TRIPOD forward A/B (same step limit): workspace-hit share 0.55→0.47,
stride workspace-hit fraction 0.47→0.37, propulsion +2.1 mm mean, **0 held**,
gate still passed. Prior WAVE A19 abort risk remains — keep opt-in only; do
**not** promote defaults; do not enable on WAVE screens. Rollback: unset the
flag. A/B snapshot:
[stride-intervention-ab-stance-shift-forward-walk-20261202.json](contact-snapshots/stride-intervention-ab-stance-shift-forward-walk-20261202.json).

### Broader scoring — next-ranked limiters (±X, opt-in only)

Short forward/reverse step-limit 600 A/Bs after workspace_reach
(2026-12-02 Europe/London):

| Limiter | Opt-in lever | Verdict |
| --- | --- | --- |
| hold_wait | `HEXAPOD_DISABLE_STABILITY_HOLDS=1` | **Diagnostic only** — zeros hold share; propulsion ~flat; not an intervention |
| stroke_clamp | *(none dedicated)* | **No dedicated lever** — co-moves with workspace candidate on forward |
| unload_delay | `HEXAPOD_SWING_UNLOAD_HOLD_SCREEN=1` | **Reject for unload** — path length up, but unload time and swing contact worsen |
| workspace_reach (broader) | `HEXAPOD_NOMINAL_STANCE_SHIFT_SCREEN=1` | **Keep opt-in** on TRIPOD ±X — reverse mirrors forward workspace-share cut |

Snapshot:
[stride-next-limiter-ab-forward-reverse-20261202.json](contact-snapshots/stride-next-limiter-ab-forward-reverse-20261202.json).
Catalogue: `scripts/rank_stride_limiters.py` → `next_limiter_candidates`.

### Sustained / clearance scoring — workspace stance-shift (opt-in only)

TRIPOD slow-forward clearance + sustained ±X (`HEXAPOD_WALK_TEST_STEP_LIMIT=1800`)
A/B under `HEXAPOD_NOMINAL_STANCE_SHIFT_SCREEN=1` (2026-12-02 Europe/London):

| Gate | Baseline → opt-in | Retain |
| --- | --- | --- |
| `slow_fwd_walk_foot_clearance` | both **passed**; tip 17.3→16.7 mm (−0.62 mm soft) | keep |
| sustained `forward_walk` @1800 | ws_share 0.59→0.52; hit frac 0.54→0.47; 0 held; prop +0.9 mm | keep |
| sustained `reverse_walk` @1800 | ws_share 0.59→0.51; 0 held; path length up | keep |

**Verdict:** keep opt-in only after sustained/clearance. Do **not** promote
defaults; do not enable on WAVE screens (A19 risk). Rollback: unset the flag.
Snapshot:
[stride-sustained-clearance-ab-stance-shift-20261202.json](contact-snapshots/stride-sustained-clearance-ab-stance-shift-20261202.json).

## Gaps (next §5 slices)

1. **Physical supply** — deferred with physical work.
2. **WAVE risk** — stance-shift stays forbidden on WAVE screens / promotion.

Recommended next slice: freeze the workspace stance-shift candidate as
opt-in-only and resume physical-supply accounting when the pilot resumes.
