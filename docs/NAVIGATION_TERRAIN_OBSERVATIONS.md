# Simulated terrain observations (§6.2)

Observation / fixture slice for
[LOCOMOTION_ROADMAP §6.2](LOCOMOTION_ROADMAP.md#6-coordinate-navigation-with-executable-footholds).
Builds on [§6.1 executable motion](NAVIGATION_EXECUTABLE_FOOTHOLDS.md).
Defaults stay off. Physical work and sensor / ToF authority remain deferred
([MATRIX_TOF_TERRAIN_FUSION_PLAN](MATRIX_TOF_TERRAIN_FUSION_PLAN.md) is a
pointer only).

## Contract

Represent local terrain with:

| Field | Role |
| --- | --- |
| Ground estimate `ground_z_m` | Mean of valid sample heights |
| Uncertainty `uncertainty_z_m` | RMS of per-sample σ_z |
| Observation time | Capture timestamp; freshness vs query time |
| Unknown space | `unknown_fraction` from missing / invalid returns |

`sensor_authority` is **always false** in this slice. No live `LocalMap` /
`NavigationManager` wiring. Foothold admission continues in
[NAVIGATION_TERRAIN_FOOTHOLD_ADMISSION.md](NAVIGATION_TERRAIN_FOOTHOLD_ADMISSION.md)
(§6.3).

## Module

- Header: `hexapod-server/include/control/nav_terrain_observation.hpp`
- Source: `hexapod-server/src/control/nav_terrain_observation.cpp`
- Host test: `hexapod-server/tests/test_nav_terrain_observation.cpp`
- Catalogue: `scripts/list_navigation_executable_footholds.py` → `terrain_fixtures`

Synthesize matched observations from a `ReferenceTerrain`, then
`summarize` / `classify` against that reference.

## Fixtures

| Id | Kind | Notes |
| --- | --- | --- |
| `PlaneKnown` | Plane | Flat floor; fully known; fresh |
| `SlopeChange` | Slope | z rises with +x |
| `EdgeDrop` | Edge | Drop past `edge_x_m` |
| `LowObstacle` | Low obstacle | Local height bump |
| `MissingReturns` | Missing returns | ≥50% invalid samples |
| `StaleObservation` | Plane (stale) | Age > timeout → no match |
| `UnknownSpaceDominant` | Missing (vs plane ref) | High missing_fraction disagrees with plane |

## Build / test (from `hexapod-server/`)

```bash
cmake -S . -B build-tests
cmake --build build-tests -j2 --target test_nav_terrain_observation
./build-tests/test_nav_terrain_observation
python3 ../scripts/list_navigation_executable_footholds.py
```

## Non-goals (this PR)

- Sensor / matrix-ToF authority or calibration on hardware
- Live map fusion or foothold admission (§6.3)
- Promoting defaults or changing production navigation
