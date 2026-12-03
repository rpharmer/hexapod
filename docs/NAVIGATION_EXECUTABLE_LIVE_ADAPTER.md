# Opt-in live NavigationManager / nav.goto + nav.waypoints adapter

Wires pure §6.1 `nav_executable::evaluate` / `evaluateLifecycle` into
`NavigationManager::mergeIntent` for:

- `nav.goto` (map-aware single goal)
- `nav.waypoints` (raw waypoint route; advances on arrival)

Defaults stay **off**. Measured owner retains release. Sensor / ToF authority
stays deferred (`sensor_authority` always false).

Builds on the §6 pure fixture track
([NAVIGATION_EXECUTABLE_FOOTHOLDS.md](NAVIGATION_EXECUTABLE_FOOTHOLDS.md)).

## Enable (opt-in)

Same flag family for both paths:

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

### `nav.goto`

On each `mergeIntent` tick for an active map-aware goal:

1. Refresh the local map; on empty / blocked / failed segment call
   `planOrBlock` so occupied goals and mid-route obstacles replan through
   `NavigationManager` (the prior bypass drove occupied goals at nominal
   speed with `replan_count==0`).
2. Keep the planned segment; leave the legacy bridge idle.
3. Feed the first remaining planned waypoint into a §6.1 request.
   `require_final_yaw` only when the segment reaches the true terminal
   goal cell (horizon-truncated A* arrival is **not** goal completion —
   clear and replan the remainder).
4. Pure body-Y legs inside the short strafe envelope use `LateralCorrection`.
   Short diagonals and lateral goals beyond the strafe envelope use
   `TurnAndWalk`. Keep that mode until the active waypoint changes so
   turning and walking can complete the approach.
5. Run `evaluateLifecycle` (cancel / replace / plan_blocked / settle).
6. Map Progress/Adjust → planar `MotionIntent`; Stop → zero planar command.
7. Terminal / waypoint arrival uses the same position tol as §6.1
   `goal_tolerance_m` (avoids 25 mm-grid replan loops ~40 mm from goal).

Map-unavailable (stale primary observations) still stops. Host coverage:
occupied-goal, mid-route obstacle, yaw-only, partial-segment 1.0 m / 0.55 m,
short lateral, fine-grid near-goal arrival with both flag settings, and
complete 120 × 120 mm diagonal and 200 mm lateral routes with terminal
heading checks.

### `nav.waypoints`

1. Drive toward `waypoints[index]` via the same evaluator.
2. Intermediate waypoints skip final-yaw settle; the last waypoint settles yaw.
3. On GoalReached / ZeroDisplacement, advance one waypoint (same tick) and
   continue; completing the last waypoint completes navigation.
4. Legacy `NavLocomotionBridge` stays idle while the live path owns planar
   commands. Monitor exposes `executable_waypoint_index`.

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
- Hook: `NavigationManager::mergeIntent` when live enabled for goto or waypoints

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
