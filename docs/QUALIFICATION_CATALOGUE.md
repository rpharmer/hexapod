# Simulation qualification catalogue

Observation-only inventory for
[LOCOMOTION_ROADMAP §2](LOCOMOTION_ROADMAP.md#2-make-simulation-qualification-routine).
Defaults stay off. Physical work remains deferred. This document does not
promote flags or declare a release profile.

List the machine-readable staging table from the repository root:

```bash
python3 scripts/list_qualification_catalogue.py
python3 scripts/list_qualification_catalogue.py --json
python3 scripts/list_qualification_catalogue.py --stage level-floor-matrix
```

## Staged screens vs current coverage

| §2 screen | In-tree coverage today | Primary harness | Telemetry / observations scored |
| --- | --- | --- | --- |
| Fast invariants | Partial. Compact fixtures and CTests cover ownership clock, retain gates, booked path, interruption verdicts, feasibility and some contact/clearance probes. Deterministic stale/failed-commit/competing-release/fault-priority paths are not one catalogue. | `hexapod-server/tests/test_measured_handoff_coordinator.cpp`, `test_qualify_handoff_verdicts.py`, `test_tripod_support_exchange`, locomotion / native observation CTests | Unit fixtures; not the lockstep UDP telemetry path |
| Controlled replays | Strong for WAVE↔TRIPOD handoff routes. `summary.json` records binaries SHA-256, settings, digests, limits. Paired passing comparisons exist for several retain/handoff gates. Short restored-suffix cutpoints are still rare. | `scripts/qualify_gait_handoffs.py` | Foot-physics / exchange traces; command travel audit vs telemetry projection when motion shadow is on |
| Level-floor matrix | Partial. Regression suite covers stand→walk, steady forward, turn-in-place, mixed gait, sparse/low support, timeout fallback, tilt safety, aggressive governor attenuation. Qualify covers diagonal, stop/restart, reverse, height and contention variants. §3 catalogues both-strafes, forward-diagonals (±π/4), reverse-diagonals (±3π/4), both-yaw and intentional refusal boundaries; dedicated very-slow/idle-only rows remain thin. | `test_locomotion_regression_suite` + qualify cases | Regression metrics (fault, holds, strides, tilt, command/cadence scale). Qualify: clearance, penetration, solver status, progress ≥70%, interruption verdicts |
| Disturbance matrix | Partial. Timing neighbors (±5 ms) and raised-support / height fall remain as plant peers. Host `test_disturbance_matrix` catalogues separately attributable friction, contact-order, missing samples, delayed observations, clock/link interrupts and solver-hold development screens; withheld extremes stay distinct and unscored. | `test_disturbance_matrix` + qualify neighbors; [DISTURBANCE_MATRIX.md](DISTURBANCE_MATRIX.md) | Host attribution verdicts; qualify peers keep parent-route scoring |
| Release checks | Partial. Long-walk observability / contact-health and qualify double-exchange / repeated-diagonal act as longer routes. Repeated host results, isolated qualification tracing, declared software matrix + rollback profile are not packaged as a release gate. | Regression long-walk + qualify focused matrix | Digests and swing scores; no named release profile artifact yet |

## Focused qualify route sets

| Set | Cases | Question answered |
| --- | --- | --- |
| `DISTURBANCE_DEVELOPMENT_CASES` / `DISTURBANCE_WITHHELD_CASES` | Friction, contact-order, missing samples, delayed observations, clock/link interrupts, solver hold (+ timing/height peers); withheld extremes separate | Can each disturbance axis be attributed separately without confounding? (host fixtures; see [DISTURBANCE_MATRIX.md](DISTURBANCE_MATRIX.md)) |
| `BATCH5_ROUTE_MATRIX` | Diagonal ±0/±5 ms, stop-in-flight ±0/±5 ms, stop-in-handback, reverse-in-handback | Does measured-handoff + exchange retain clearance and interruption ownership on the focused WAVE↔TRIPOD routes? |
| Timing suite (`CASES` / `--extended`) | Nominal and RIPPLE/WAVE/TRIPOD timing offsets | Do ordinary handoff timing neighbors keep clearance and progress? |
| Height / raised support | Height rise/level/fall, raised R2/L1 | Does exchange survive height and uneven support? |
| `WAVE_HEIGHT_ENVELOPE_MATRIX` | level 0.120 / rise 0.155 / fall 0.110 | Default-supported WAVE height envelope retain screen (§3); named retains in `WAVE_HEIGHT_ENVELOPE_RETAINS` |
| `TRIPOD_JOINT_RATE_ENVELOPE_MATRIX` | `forward_walk` / `reverse_walk` @ 0.20 m/s | TRIPOD joint-rate margin screen (§3); named retains in `TRIPOD_JOINT_RATE_ENVELOPE_RETAINS` vs no-load slew |
| `TRIPOD_STRAFE_ENVELOPE_MATRIX` | `compass_strafe_left` / `compass_strafe_right` @ 0.05 m/s | TRIPOD ±Y strafe screen (§3); lateral tracking/clearance retains in `TRIPOD_STRAFE_ENVELOPE_RETAINS` |
| `RIPPLE_SLOW_ENVELOPE_MATRIX` | `gait_compare_ripple` @ 0.06 m/s +X | Fixed-gait RIPPLE slow seed (§3); forward-like retains in `RIPPLE_SLOW_ENVELOPE_RETAINS` |
| `GOVERNOR_REFUSAL_ENVELOPE_MATRIX` | `aggressive_governor` / `command_timeout_fallback` | Intentional outside-envelope refusals (§3); soft scale vs freshness hard-stop |
| `LIMITING_LEG_EVIDENCE` | `forward_walk`→L1 / `reverse_walk`→L3 | §3 limiting-leg retains from walk_distance workspace hits; JSON emit includes per-leg limited samples |
| `CADENCE_ENVELOPE_MATRIX` | `forward_walk` / `reverse_walk` @ ~0.79 Hz; `aggressive_governor` min_cadence | §3 cadence axis: speed-coupled default + governor-scaled boundary; walk_distance emits mean gait Hz / cadence_scale |
| `INDEPENDENT_CADENCE_SWEEP_BLOCKER` / `INDEPENDENT_CADENCE_HOST_SWEEP` | plant sweep blocked; host forced cadence_scale @ 0.20 m/s → 0.966/0.821/0.579 Hz | §3 independent Hz: no plant knob; host substitute only |
| `DEFAULT_PROFILE_STUB` / `ROLLBACK_PROFILE_STUB` | `level_floor_sim_candidate_v0` → `level_floor_sim_rollback_v0` | §3 observation-only named config + rollback pointer; defaults remain off |
| Opening interruption | Stop during drain / height-hold, reverse during height-hold | Does WAVE opening stop/reverse still hand back cleanly? |
| Contention | Height-rise and yaw contention variants | Does receiver contention remain attributable? |

Usual opt-in exchange stack for the focused matrix (still defaults off):
`--wave-support-exchange --wave-exchange-reach-shift --wave-ascent-wait
--wave-slot-audit --wave-motion-shadow --release-clock --shared-landing
--tripod-bounded-return --tripod-travel-audit --tripod-issued-start
--tripod-issued-start-at-ms 40735 --tripod-lift-first --tripod-entry-phase-hold
--tripod-return-traction --tripod-measured-return --tripod-group-return`
and `--measured-handoff` when exercising the live coordinator. Do not add
stance-reservation / backup / apex extras unless that comparison is the
question under test.

## Telemetry gap audit (observation-only)

Roadmap §2 asks each operating point to retain clearance, contact before
lift and after touchdown, stance slip, chassis height and tilt, reserved
reach, joint angles and rates, solver holds, and control timing, plus
commanded progress along the requested direction separate from lateral
drift and yaw error.

| Observation | Qualify / regression today | Gap |
| --- | --- | --- |
| Clearance / penetration | Qualify middle-clearance and peak penetration gates | OK for handoff routes |
| Contact before lift / after touchdown | Swing scoring + loaded touchdown / interruption retain checks | Not uniform across level-floor regression cases |
| Commanded progress (along request) | `command_progress` and travel audit `simulated_progress_ratio` | Lateral drift and yaw error are not first-class qualify failures |
| Chassis height / tilt | Partial via pose traces and tilt-safety regression | No per-operating-point height/tilt retain table in qualify summary |
| Stance slip | Not scored as a catalogue metric | Gap |
| Reserved reach | Foothold reach trace + slot audit when enabled | Opt-in only; not a release retain |
| Joint angles / rates | Travel audit issued joints; rate feasibility CTests | Not retained per qualify case as rate envelopes |
| Solver holds | `solver_status_counts` / regression hold counters | OK |
| Control timing | Unpaced vs paced; dispatch fields on fusion faults | Misses not split controller / estimator / transport / sim by default |
| Binary + config identity | `binaries_sha256` + settings in `summary.json` | Model/solver revision and sensor timestamp rules are not explicit summary fields |
| Intentionally deferred step | Deferred WAVE step audit when exchange flags on | Not generalized beyond WAVE exchange |

## How to use this catalogue

1. Targeted change → pick the §2 screen and the smallest case that
   executes the path under test (unit fixture or one qualify `--case`).
2. Candidate → run a small fixed set (`BATCH5_ROUTE_MATRIX` or a named
   regression subset) with recorded flags and digests.
3. Release decision → broaden to level-floor + disturbance + long routes,
   then publish a named profile and rollback config (not defined here).

Campaign receipts stay in the roadmap campaign record and linked store
reports. No default promotion from this inventory.

Gait **operating points** (speed / direction / yaw / cadence / height) live
in [GAIT_OPERATING_ENVELOPES.md](GAIT_OPERATING_ENVELOPES.md) for roadmap §3.
