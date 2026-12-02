# Opt-in live terrain observation + foothold-admission proposals (§6.2–§6.3)

Wires pure [terrain observations](NAVIGATION_TERRAIN_OBSERVATIONS.md) and
[foothold admission](NAVIGATION_TERRAIN_FOOTHOLD_ADMISSION.md) into an opt-in
live proposal path on `NavigationManager` (map-aware ticks).

Defaults stay **off**. `sensor_authority` is always false. The measured owner
retains release — this adapter does **not** book `MeasuredHandoff`.

## Enable (opt-in)

```bash
export HEXAPOD_NAV_TERRAIN_LIVE=1
```

or TOML:

```toml
[Tuning]
NavTerrainFootholdLive = true
```

(`nav_bridge.terrain_foothold_live`). Independent of the §6.1 executable live
flag (`HEXAPOD_NAV_EXECUTABLE_LIVE` / `NavExecutableFootholdsLive`).

## Behaviour (when enabled)

On map-aware `mergeIntent` ticks after a terrain snapshot refresh:

1. Sample ground-elevation cells around a body-frame candidate foothold into a
   §6.2 `ObservationSet` (when elevation data exists).
2. Summarize → `TerrainPatch` (`sensor_authority` forced false).
3. Build a §6.3 `PerceptionProposal` and run `nav_foothold_admit::evaluate`.
4. Publish verdict fields on `NavigationMonitorSnapshot` for observation.

Without elevation data the proposal is not emitted / admission refuses as
terrain unknown. Requesting sensor authority always refuses.

## Authority

| Flag | Value |
| --- | --- |
| `sensor_authority` | always false |
| `release_authority_measured_owner` | always true |
| `defaults_promoted` | always false |

## Module

- Header: `hexapod-server/include/control/nav_terrain_live_adapter.hpp`
- Source: `hexapod-server/src/control/nav_terrain_live_adapter.cpp`
- Host test: `hexapod-server/tests/test_nav_terrain_live_adapter.cpp`
- Hook: `NavigationManager::maybeEvaluateTerrainProposalLocked`

## Build / test (from `hexapod-server/`)

```bash
cmake -S . -B build-tests
cmake --build build-tests -j2 --target test_nav_terrain_live_adapter
./build-tests/test_nav_terrain_live_adapter
```

## Non-goals

- Granting sensor / matrix-ToF authority
- Booking footholds through MeasuredHandoff
- Promoting the flag to a production default
- Live §6.4 gait-choice / obstacle recovery
