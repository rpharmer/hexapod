# Navigation ↔ executable body motion (§6.1)

Observation / fixture slice for
[LOCOMOTION_ROADMAP §6](LOCOMOTION_ROADMAP.md#6-coordinate-navigation-with-executable-footholds).
Defaults stay off. Physical work and sensor / ToF authority remain deferred.
[NAVIGATION_INTERACTION_CAMPAIGN](NAVIGATION_INTERACTION_CAMPAIGN.md) and
[MATRIX_TOF_TERRAIN_FUSION_PLAN](MATRIX_TOF_TERRAIN_FUSION_PLAN.md) are pointers
only — this slice does not implement click-to-goal wiring or terrain fusion.

## Contract

Navigation requests body motion inside the current **qualified envelope**
(§3 observation seed). The pure evaluator returns one of:

| Outcome | Meaning |
| --- | --- |
| `Progress` | Executable body-frame command inside the envelope toward the goal |
| `Adjust` | Feasible command after a named adjustment (e.g. speed / yaw clamp) |
| `Stop` | No motion; named stop reason for the goal planner |

### Modes

| Mode | Policy |
| --- | --- |
| `Straight` | Hold heading; body ±X only. Dominant cross-track → `off_axis_goal`. |
| `TurnAndWalk` | Longer goals: spot-turn to path bearing (`Turning`), then walk forward (`Walking`); optional `SettlingYaw` to `goal.yaw` after XY arrival. |
| `LateralCorrection` | Short body-±Y strafe (hold heading); range ≤ 0.15 m; speed ≤ TRIPOD strafe seed 0.05 m/s. Dominant along-track or longer range → `lateral_out_of_scope`. |

### Lifecycle (pure)

`evaluateLifecycle` exercises roadmap cancel / goal replacement / blocked plan
on top of the motion evaluator (still no live `NavigationManager` adapter):

| Event | Stop / behavior |
| --- | --- |
| Cancel | `cancelled` (straight, turn-and-walk, lateral) |
| Goal replacement | prior → `goal_replaced`; new request re-evaluated |
| Blocked plan | `plan_blocked` (no motion command) |
| Overshoot | `overshoot` (along-track settled, cross-track remains) |
| Final settling | `SettlingYaw` then `goal_reached` when XY+yaw inside tolerance |

Terrain footholds remain a later §6.2 slice. No live adapter in this PR.

Dispatch: `nav_executable::evaluate` → mode by `Request.mode`; lifecycle via
`evaluateLifecycle`.

## Module

- Header: `hexapod-server/include/control/nav_executable_motion.hpp`
- Source: `hexapod-server/src/control/nav_executable_motion.cpp`
- Host test: `hexapod-server/tests/test_nav_executable_motion.cpp`
- Catalogue: `scripts/list_navigation_executable_footholds.py`

Envelope seed mirrors `level_floor_sim_candidate_v0` supported speeds
(TRIPOD nominal 0.08 m/s, max ±X 0.20 m/s, strafe 0.05 m/s, spot yaw
0.45 rad/s). Not a release profile.

## Fixtures

### Straight approach

| Id | Expected |
| --- | --- |
| `StraightApproachProgress` | Progress at nominal +vx |
| `SpeedClampAdjust` | Adjust `speed_clamped_to_envelope` |
| `GoalReachedStop` | Stop `goal_reached` |
| `CancelStop` | Stop `cancelled` |
| `ReverseApproachProgress` | Progress at nominal −vx |
| `OffAxisRejectStop` | Stop `off_axis_goal` |
| `OvershootStop` | Stop `overshoot` |

### Turn-and-walk (longer goals)

| Id | Expected |
| --- | --- |
| `TurnAndWalkTurnPhaseProgress` | Progress `turning` (yaw-only toward path bearing) |
| `TurnAndWalkWalkPhaseProgress` | Progress `walking` (+vx once aligned) |
| `TurnAndWalkYawClampAdjust` | Adjust `yaw_rate_clamped_to_envelope` |
| `TurnAndWalkFinalYawSettle` | Progress `settling_yaw` after XY |
| `TurnAndWalkGoalReachedStop` | Stop `goal_reached` (XY+yaw) |
| `TurnAndWalkYawUnavailableStop` | Stop `yaw_not_in_envelope` |

### Short lateral correction

| Id | Expected |
| --- | --- |
| `LateralLeftProgress` | Progress `strafing` (+vy at 0.05 m/s) |
| `LateralRightProgress` | Progress `strafing` (−vy) |
| `LateralSpeedClampAdjust` | Adjust `speed_clamped_to_envelope` (strafe max) |
| `LateralGoalReachedStop` | Stop `goal_reached` |
| `LateralRangeTooLongStop` | Stop `lateral_out_of_scope` (>0.15 m) |
| `LateralAlongTrackRejectStop` | Stop `lateral_out_of_scope` |
| `LateralStrafeUnavailableStop` | Stop `strafe_not_in_envelope` |

### Lifecycle

| Id | Expected |
| --- | --- |
| `CancelStop` | Stop `cancelled` (straight) |
| `LifecycleCancelTurnAndWalk` | Stop `cancelled` mid turn-and-walk |
| `LifecycleCancelLateral` | Stop `cancelled` mid lateral |
| `LifecycleGoalReplacement` | Supersede `goal_replaced` + Progress on new goal |
| `LifecycleBlockedPlan` | Stop `plan_blocked` |
| `LifecycleOvershootStraight` / `OvershootStop` | Stop `overshoot` |
| `TurnAndWalkFinalYawSettle` | Progress `settling_yaw` |
| `LifecycleFinalSettlingComplete` | Stop `goal_reached` after settle |

## Build / test (from `hexapod-server/`)

```bash
cmake -S . -B build-tests
cmake --build build-tests -j2 --target test_nav_executable_motion
./build-tests/test_nav_executable_motion
python3 ../scripts/list_navigation_executable_footholds.py
```

## §6.2 terrain observations

Simulated terrain patches (plane / slope / edge / low obstacle / missing
returns) with uncertainty and time live in
[NAVIGATION_TERRAIN_OBSERVATIONS.md](NAVIGATION_TERRAIN_OBSERVATIONS.md)
(`nav_terrain_observation`). Sensor authority stays false.

## §6.3 terrain foothold admission

Modest-height foothold admit/refuse with reach, descent clearance, backup or
stop, and fresh contact — perception proposes, measured owner retains release:
[NAVIGATION_TERRAIN_FOOTHOLD_ADMISSION.md](NAVIGATION_TERRAIN_FOOTHOLD_ADMISSION.md)
(`nav_terrain_foothold_admission`).

## §6.4 gait choice / obstacle recovery

Autonomous gait hysteresis, endpoint replanning, and bounded obstacle recovery
(pure fixtures; entry/exit as data):
[NAVIGATION_GAIT_OBSTACLE_RECOVERY.md](NAVIGATION_GAIT_OBSTACLE_RECOVERY.md)
(`nav_gait_obstacle_recovery`).

## Live adapter (separate PR)

Opt-in `NavigationManager` / `nav.goto` wiring (default off):
[NAVIGATION_EXECUTABLE_LIVE_ADAPTER.md](NAVIGATION_EXECUTABLE_LIVE_ADAPTER.md).

## Non-goals (pure fixture PR)

- Sensor or matrix-ToF authority
- Promoting envelope defaults or WAVE enablement
- Higher-speed strafe beyond the §3 seed
