# Autonomous gait choice and obstacle recovery (§6.4)

Observation / fixture slice for
[LOCOMOTION_ROADMAP §6.4](LOCOMOTION_ROADMAP.md#6-coordinate-navigation-with-executable-footholds).
Builds on [§6.1 motion](NAVIGATION_EXECUTABLE_FOOTHOLDS.md),
[§6.2 terrain](NAVIGATION_TERRAIN_OBSERVATIONS.md), and
[§6.3 foothold admission](NAVIGATION_TERRAIN_FOOTHOLD_ADMISSION.md).
Defaults stay off. No live authority. Sensor / ToF authority remains deferred.

## Contract

Three pure capabilities, evaluated as host fixtures only:

| Capability | Rule |
| --- | --- |
| Autonomous gait choice | WAVE ↔ TRIPOD via hysteresis data; RIPPLE never automatic |
| Endpoint replanning | Lateral alternate within `max_endpoint_shift_m` or stop |
| Bounded obstacle recovery | Lateral offset within step/offset bounds; clear → exit; exhausted → stop |

Entry / exit conditions and hysteresis live as **data**
(`GaitHysteresisTable`, `RecoveryLimits`), seeded from §3 envelope
observations. They do not promote runtime defaults.

`live_authority` and `defaults_promoted` stay false on every decision.

## Hysteresis (observation)

| Field | Value | Role |
| --- | --- | --- |
| `enter_tripod_mps` | 0.08 | WAVE → TRIPOD entry |
| `exit_tripod_mps` | 0.05 | TRIPOD → WAVE exit |
| band (0.05, 0.08) | hold current | avoid mode chatter |
| `min_stable_ticks` | 3 | dwell before transition |
| support boundary | must be safe | handback gate |
| RIPPLE auto | forbidden | slow_seed_only |

## Module

- Header: `hexapod-server/include/control/nav_gait_obstacle_recovery.hpp`
- Source: `hexapod-server/src/control/nav_gait_obstacle_recovery.cpp`
- Host test: `hexapod-server/tests/test_nav_gait_obstacle_recovery.cpp`
- Catalogue: `scripts/list_navigation_executable_footholds.py` → `gait_obstacle_recovery_fixtures`

## Fixtures

### Gait choice

| Id | Expected |
| --- | --- |
| `HoldTripodInHysteresisBand` | Hold `in_hysteresis_band` |
| `EnterTripodFromWave` | Transition → TRIPOD |
| `ExitTripodToWave` | Transition → WAVE |
| `RefuseRippleAutomatic` | Refuse `ripple_not_automatic` |
| `ChatterBlockedHold` | Hold `chatter_avoidance` |
| `UnsafeSupportBoundaryHold` | Hold `support_boundary_unsafe` |

### Endpoint replan

| Id | Expected |
| --- | --- |
| `DirectTravelNoObstacleHold` | Hold `path_clear` |
| `ReplanLateralOffsetProgress` | Replan `lateral_alternate_available` |
| `ReplanBeyondBoundStop` | StopFallback `replan_exceeds_bound` |
| `OccupancyBlockedNoAlternateStop` | StopFallback `no_alternate_endpoint` |

### Bounded recovery

| Id | Expected |
| --- | --- |
| `RecoveryLateralProgress` | Recover `recovery_offset_available` |
| `RecoveryClearExitProgress` | Hold `recovery_clear` (exit) |
| `RecoveryBoundExhaustedStop` | StopFallback `recovery_bound_exhausted` |
| `ObstacleNegotiateThenStopFallback` | StopFallback `stop_available_fallback` |

## Build / test (from `hexapod-server/`)

```bash
cmake -S . -B build-tests
cmake --build build-tests -j2 --target test_nav_gait_obstacle_recovery
./build-tests/test_nav_gait_obstacle_recovery
python3 ../scripts/list_navigation_executable_footholds.py
```

## Non-goals (this PR)

- Live NavigationManager / MeasuredHandoff / UDP `nav.goto` adapter
- Promoting envelope defaults or automatic gait in production
- Granting sensor or matrix-ToF authority
- Physical pilot admission
