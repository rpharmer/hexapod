# Opt-in live NavigationManager / nav.goto adapter

Wires pure §6.1 `nav_executable::evaluate` / `evaluateLifecycle` into
`NavigationManager::mergeIntent` for `nav.goto` (map-aware single goal).
Defaults stay **off**. Measured owner retains release. Sensor / ToF authority
stays deferred (`sensor_authority` always false).

Builds on the §6 pure fixture track
([NAVIGATION_EXECUTABLE_FOOTHOLDS.md](NAVIGATION_EXECUTABLE_FOOTHOLDS.md)).

## Enable (opt-in)

Either:

```bash
export HEXAPOD_NAV_EXECUTABLE_LIVE=1
```

or TOML:

```toml
[Tuning]
NavExecutableFootholdsLive = true
```

(`nav_bridge.executable_footholds_live` in `control_config::NavBridgeConfig`).

When both are off (default), the existing `NavLocomotionBridge` path is unchanged.

## Behaviour (when enabled)

On each `mergeIntent` tick for an active map-aware goal:

1. Build a §6.1 request from pose + goal (straight vs turn-and-walk by range).
2. Run `evaluateLifecycle` (cancel / replace / plan_blocked / settle).
3. Map Progress/Adjust → planar `MotionIntent`; Stop → zero planar command.
4. Terminal stops complete / fail / cancel the navigation lifecycle.

Map-unavailable (stale primary observations) still stops. Raw
`nav.waypoints` keeps the legacy bridge (this slice is `nav.goto` only).

## Authority

| Flag | Value |
| --- | --- |
| `sensor_authority` | always false |
| `release_authority_measured_owner` | always true |
| `defaults_promoted` | always false |

The adapter proposes body planar velocity only. It does not book footholds or
grant perception release authority.

## Module

- Header: `hexapod-server/include/control/nav_executable_live_adapter.hpp`
- Source: `hexapod-server/src/control/nav_executable_live_adapter.cpp`
- Host test: `hexapod-server/tests/test_nav_executable_live_adapter.cpp`
- Hook: `NavigationManager::mergeIntent` when live enabled + map-aware goal

## Build / test (from `hexapod-server/`)

```bash
cmake -S . -B build-tests
cmake --build build-tests -j2 --target test_nav_executable_live_adapter
./build-tests/test_nav_executable_live_adapter
```

## Non-goals

- Promoting the flag to a production default
- Sensor / matrix-ToF authority
- Live gait-choice / obstacle-recovery (§6.4) inside the manager
- Changing raw waypoint (`nav.waypoints`) behaviour
