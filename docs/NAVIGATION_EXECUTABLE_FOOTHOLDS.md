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
| `Adjust` | Feasible command after a named adjustment (e.g. speed clamp) |
| `Stop` | No motion; named stop reason for the goal planner |

Straight approach only (hold heading; body ±X). Turn-and-walk, short lateral
correction, cancel/replace on the live `NavigationManager`, and terrain
footholds are later slices.

## Module

- Header: `hexapod-server/include/control/nav_executable_motion.hpp`
- Source: `hexapod-server/src/control/nav_executable_motion.cpp`
- Host test: `hexapod-server/tests/test_nav_executable_motion.cpp`
- Catalogue: `scripts/list_navigation_executable_footholds.py`

Envelope seed mirrors `level_floor_sim_candidate_v0` supported speeds
(TRIPOD nominal 0.08 m/s, max ±X 0.20 m/s, strafe 0.05 m/s). Not a release
profile.

## Fixtures

| Id | Expected |
| --- | --- |
| `StraightApproachProgress` | Progress at nominal +vx |
| `SpeedClampAdjust` | Adjust `speed_clamped_to_envelope` |
| `GoalReachedStop` | Stop `goal_reached` |
| `CancelStop` | Stop `cancelled` |
| `ReverseApproachProgress` | Progress at nominal −vx |
| `OffAxisRejectStop` | Stop `off_axis_goal` |
| `OvershootStop` | Stop `overshoot` |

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
- Obstacle replanning / gait selection
