# Terrain foothold admission (§6.3)

Observation / fixture slice for
[LOCOMOTION_ROADMAP §6.3](LOCOMOTION_ROADMAP.md#6-coordinate-navigation-with-executable-footholds).
Builds on [§6.1 motion](NAVIGATION_EXECUTABLE_FOOTHOLDS.md) and
[§6.2 terrain observations](NAVIGATION_TERRAIN_OBSERVATIONS.md).
Defaults stay off. Sensor / ToF authority remains deferred.

## Contract

Perception may **propose** a foothold from mapped terrain. Admission requires:

| Gate | Rule |
| --- | --- |
| Modest height | \|mapped − nominal\| ≤ 0.030 m |
| Reach | `reach_margin_m` ≥ 0 |
| Descent clearance | clearance ≥ required minimum |
| Backup or stop | reachable backup **or** stop available |
| Fresh contact | `contact_fresh` |
| Map vs touchdown | if measured, \|map − touchdown\| ≤ 0.015 m |

Verdicts: `Admit`, `Refuse` (named reason), or `StopFallback` (no backup but
stop available).

**Perception influences proposals; the measured owner retains release
authority.** `sensor_authority` is always false. Requesting sensor authority
refuses with `sensor_authority_forbidden`.

## Module

- Header: `hexapod-server/include/control/nav_terrain_foothold_admission.hpp`
- Source: `hexapod-server/src/control/nav_terrain_foothold_admission.cpp`
- Host test: `hexapod-server/tests/test_nav_terrain_foothold_admission.cpp`
- Catalogue: `scripts/list_navigation_executable_footholds.py` → `foothold_admission_fixtures`

## Fixtures

| Id | Expected |
| --- | --- |
| `ModestHeightAdmit` | Admit |
| `StopFallbackAdmit` | StopFallback (stop, no backup) |
| `HeightTooLargeRefuse` | Refuse `height_change_too_large` |
| `OutOfReachRefuse` | Refuse `out_of_reach` |
| `DescentClearanceRefuse` | Refuse `descent_clearance_insufficient` |
| `NoBackupOrStopRefuse` | Refuse `no_backup_or_stop` |
| `ContactNotFreshRefuse` | Refuse `contact_not_fresh` |
| `MappedTouchdownDisagreeRefuse` | Refuse `mapped_touchdown_disagree` |
| `TerrainUnknownRefuse` | Refuse `terrain_unknown` |
| `SensorAuthorityRequestRefuse` | Refuse `sensor_authority_forbidden` |

## Build / test (from `hexapod-server/`)

```bash
cmake -S . -B build-tests
cmake --build build-tests -j2 --target test_nav_terrain_foothold_admission
./build-tests/test_nav_terrain_foothold_admission
python3 ../scripts/list_navigation_executable_footholds.py
```

## Non-goals (this PR)

- Live MeasuredHandoff / NavigationManager booking
- Granting sensor or matrix-ToF authority
- Promoting gait selection in production (see
  [§6.4 fixtures](NAVIGATION_GAIT_OBSTACLE_RECOVERY.md))
