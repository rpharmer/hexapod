# Disturbance matrix (§2 depth)

Observation-only catalogue and host fixtures for
[LOCOMOTION_ROADMAP §2](LOCOMOTION_ROADMAP.md#2-make-simulation-qualification-routine)
disturbance-matrix depth. Defaults stay off. Physical work remains deferred.

List machine-readable rows from the repository root:

```bash
python3 scripts/list_qualification_catalogue.py --stage disturbance-matrix
# or:
python3 scripts/list_disturbance_matrix.py
```

Host fixture binary (server tests build):

```bash
cd hexapod-server
ctest --preset tests -R disturbance_matrix --output-on-failure
```

## Development vs withheld

| Set | Role |
| --- | --- |
| **Development** | Separately attributable single-axis screens. May be exercised and scored by `test_disturbance_matrix`. |
| **Withheld** | Catalogued extremes / compound cases. Evaluate to `withheld` — not development gates and not green qualify rows. |

Multi-axis disturbances on the development path refuse as `refuse_confounded` so attribution stays separable.

## Focused screens

| Axis | Development fixtures | Withheld (not scored) |
| --- | --- | --- |
| Friction | `FrictionLowDevelopment`, `FrictionHighDevelopment` | `FrictionExtremeWithheld` |
| Contact order | `ContactOrderSwapDevelopment` | `ContactOrderChaosWithheld` |
| Missing contact samples | `MissingContactSamplesDevelopment` | `MissingSamplesBurstWithheld` |
| Delayed observations | `DelayedObservationDevelopment` | `DelayedObservationLongWithheld` |
| Clock interruption | `ClockInterruptionDevelopment` | `ClockSkewCompoundWithheld` |
| Link interruption | `LinkInterruptionDevelopment` | `LinkInterruptDuringExchangeWithheld` |
| Solver hold | `SolverHoldDevelopment` | — |
| Touchdown timing / height peers | `TouchdownTimingEarlyDevelopment`, `HeightPerturbDevelopment` | (qualify neighbors remain in catalogue) |

Existing qualify timing neighbors (±5 ms) and raised-support / height-fall cases stay listed under the disturbance-matrix stage as plant peers; host fixtures add the friction / observation / link-clock axes that were previously uncatalogued.

## Implementation

- `hexapod-server/include/control/disturbance_matrix.hpp`
- `hexapod-server/src/control/disturbance_matrix.cpp`
- `hexapod-server/tests/test_disturbance_matrix.cpp`

No Tuning flags, env promotion, or sensor/ToF authority. This inventory does not declare a release profile.
