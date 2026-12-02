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
| `TurnAndWalk` | For longer goals: spot-turn to path bearing (`Turning`), then walk forward (`Walking`); optional `SettlingYaw` to `goal.yaw` after XY arrival. |

Short lateral correction, cancel/replace on the live `NavigationManager`, and
terrain footholds remain later slices. No live adapter in this PR.

Dispatch: `nav_executable::evaluate` → straight or turn-and-walk by
`Request.mode`.

## Module

- Header: `hexapod-server/include/control/nav_executable_motion.hpp`
- Source: `hexapod-server/src/control/nav_executable_motion.cpp`
- Host test: `hexapod-server/tests/test_nav_executable_motion.cpp`
- Catalogue: `scripts/list_navigation_executable_footholds.py`

Envelope seed mirrors `level_floor_sim_candidate_v0` supported speeds
(TRIPOD nominal 0.08 m/s, max ±X 0.20 m/s, strafe 0.05 m/s, spot yaw
0.45 rad/s). Not a release profile. Turn-and-walk uses nominal yaw
0.30 rad/s (clamped to max).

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

## Build / test (from `hexapod-server/`)

```bash
cmake -S . -B build-tests
cmake --build build-tests -j2 --target test_nav_executable_motion
./build-tests/test_nav_executable_motion
python3 ../scripts/list_navigation_executable_footholds.py
```

## Non-goals (this PR)

- Live `NavigationManager` / UDP `nav.goto` adapter
- Sensor or matrix-ToF authority
- Promoting envelope defaults or WAVE enablement
- Short lateral correction / obstacle replanning / gait selection
