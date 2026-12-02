# Opt-in live §6.4 gait-choice / obstacle-recovery proposals

Wires pure [gait choice / obstacle recovery](NAVIGATION_GAIT_OBSTACLE_RECOVERY.md)
into an opt-in live **proposal** path on `NavigationManager` (map-aware ticks).

Defaults stay **off**. Proposals only: no gait-default promotion, no plant
mutation from recovery offsets, no MeasuredHandoff booking.
`sensor_authority` and `live_authority` stay false. Measured owner retains
release.

## Enable (opt-in)

```bash
export HEXAPOD_NAV_OBSTACLE_LIVE=1
```

or TOML:

```toml
[Tuning]
NavObstacleRecoveryLive = true
```

(`nav_bridge.obstacle_recovery_live`). Independent of executable and terrain
live flags.

## Behaviour (when enabled)

On map-aware `mergeIntent` ticks after a terrain snapshot refresh:

1. **Gait choice** — WAVE↔TRIPOD hysteresis as observation data; RIPPLE never
   automatic.
2. **Endpoint replan** — if nearest obstacle is close, propose a bounded
   lateral alternate or stop-fallback when beyond bound.
3. **Bounded recovery** — lateral offset proposal within step/offset limits;
   clear → exit; exhausted → stop.

Results are published on `NavigationMonitorSnapshot` for observation only.

## Authority

| Flag | Value |
| --- | --- |
| `sensor_authority` | always false |
| `live_authority` | always false |
| `release_authority_measured_owner` | always true |
| `defaults_promoted` | always false |

## Module

- Header: `hexapod-server/include/control/nav_obstacle_live_adapter.hpp`
- Source: `hexapod-server/src/control/nav_obstacle_live_adapter.cpp`
- Host test: `hexapod-server/tests/test_nav_obstacle_live_adapter.cpp`
- Hook: `NavigationManager::maybeEvaluateObstacleProposalLocked`

## Build / test (from `hexapod-server/`)

```bash
cmake -S . -B build-tests
cmake --build build-tests -j2 --target test_nav_obstacle_live_adapter
./build-tests/test_nav_obstacle_live_adapter
```

## Non-goals

- Applying gait transitions or recovery offsets to production intents
- Granting sensor / ToF authority
- Booking footholds through MeasuredHandoff
- Promoting hysteresis tables to runtime defaults
