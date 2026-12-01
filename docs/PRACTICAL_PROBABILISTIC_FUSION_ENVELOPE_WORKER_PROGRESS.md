# Practical fusion: envelope, explicit restart and bounded worker

Date: 2026-11-03. **Software development, not qualification or hardware work.**
Parent: [practical probabilistic plan](PRACTICAL_PROBABILISTIC_FUSION_PLAN.md).
Previous: [reference/fault checkpoint](PRACTICAL_PROBABILISTIC_FUSION_B1_B3_PROGRESS.md#8-same-input-reference-and-robustness-batch).

## 1. What changed

Three subsequent software batches are implemented. The reduced filter's dynamics,
noise settings and live production selection did not change.

1. Independent forward generation now has private development motion variants
   near the height/speed/tilt/yaw envelope and a faster changing-motion family.
2. A test-local session adds explicit restart and epoch fencing, without a
   stationary assumption or inherited certainty.
3. A real asynchronous test-local worker adds bounded queues, cancellation,
   deadline/consumption checks and reference-host resource instrumentation.

These are not RobotRuntime integration or a new production mode. Physical
profiles remain unknown/rejected; no sensor, network, servo or relay was used.
Qualification and control flags remain false.

## 2. Motion-envelope development

The generator still supplies only profile metadata and delivered observations
to the estimator. Motion variant, scenario, seed, actual noise regime and truth
stay private. The sensor operator is unchanged: point IMU, 20 ms integrated
angular flow and 100 ms range on the declared mounts.

| Family | Exercise |
| --- | --- |
| `height_low` | Height 0.102–0.108 m, up to 0.192 m/s planar motion |
| `height_high` | Height 0.192–0.198 m, increased planar motion |
| `tilt_turn` | Roll amplitude 0.20 rad, pitch 0.16 rad, yaw-rate amplitude 0.90 rad/s; coupled translation/height/rotation |
| `rapid_changes` | Analytic 3/7 rad/s planar components, changing lateral motion, 4 rad/s heave and faster attitude changes |

The fixed cases are low-height moving start; high-height strafe; tilt/turn
in-place; tilt/turn with changing translation; rapid changing translation.
Each runs once in each of the three frozen noise regimes, with separate
domain-derived seeds: **15 trajectories**, master seed 20261113. This set was
fixed before scoring, not extended until green.

All 15 meet the existing accuracy, availability, integrity and displacement
checks. Worst height RMSE is **5.134 mm**, vector velocity RMSE **6.087 mm/s**,
and tilt p95 **0.2215 degrees**. Height/velocity availability is 100% after
startup, and no ten-second displacement window fails. The selected-query
coverage sample is 15/15 height, 15/15 velocity and **14/15 tilt**. Five trials
per regime cannot establish coverage admission; no interval was widened.

Four new unit cases independently check analytic position/velocity/acceleration
and body gyro against rotation derivatives, sampled envelope limits, full
bundle validation and invalid-family rejection. These are development checks,
not a proof of every physical trajectory in the envelope.

The generator/checker sources changed to support this extension. Earlier
fixtures/scores are not rewritten; their old generator and checker remain in
their archived source snapshots. Current tools deliberately require the
generator hash matching the fixture. Do not relabel an archived run as the new
generator or bypass its checksum check.

## 3. Explicit restart policy

`tools/support/practical_probabilistic_session.hpp` wraps the same filter.

- A total acquisition gap beyond the supported 50 ms prediction span quarantines
  the session. A fresh packet alone cannot silently resume it.
- Restart is explicit, uses a strictly newer epoch and a non-backward host
  time, and resets local XY origin and broad priors. It does not add a velocity
  zero measurement, claim rest, or inherit old covariance certainty. The
  externally declared heading basis is not recalibrated by this reset.
- Output readiness waits at least 250 ms and fresh distinct evidence: two IMU,
  three range for height, plus two flow exposures for velocity. Tilt does not
  wait for range. Accepted in-lag but already-stale observations do not count
  as fresh initialization/recovery evidence.
- Unknown physical profiles, old epochs and invalid reset attempts revoke the
  session. They cannot revive a previous estimate under a new label.
- Moving reinitialization at 0.12 m/s is tested successfully without assuming
  stationary startup.

This session is exercised through the new worker. The original single-epoch
JSON replay executable remains intentionally fixed-profile: it does not gain a
new runtime reset command or silently change its earlier fault handling.

## 4. Bounded asynchronous execution

`tools/support/practical_probabilistic_worker.hpp` owns one session on a real
thread. It is not registered with the running server.

| Resource/behavior | Implemented rule |
| --- | --- |
| Pending jobs | At most 64; pending + retained count also capped at 256 |
| Unconsumed results | At most 16 |
| Filter history/replay | Existing 200 ms / 256-application limits retained |
| Overflow | Revoke pending/results; require explicit new-epoch reset |
| Restart/cancellation | Generation token fences pending, in-flight and completed old work |
| Deadline | 50 ms from query; queue and computation count, not just handler CPU |
| Consumption | Recheck result age and source freshness when the consumer takes it |
| Future/wrong-epoch evidence | Reject/revoke, never freshen by receipt time |
| Shutdown | Stop acceptance, revoke queued/results and join owned worker |

Worker results contain a state snapshot and **transport/readiness eligibility**.
They are not fully admitted observations: a future integration must still apply
the candidate's covariance/domain/usefulness caps and separate qualification
policy. No worker flag satisfies old bounded-observer flags or grants control.

The test performs **30,726 checks**, including exact synchronous-versus-threaded
mean/covariance equality through 4,001 queries (20 s synthetic acquisition),
moving restart, stale initialization evidence, wrong epoch, input/output queue
overflow, in-flight cancellation, computation/queue/consumer deadline misses,
future delivery and shutdown. History remains bounded and old results do not
cross reset generations. This is not a ten-minute real-time soak.

Address/undefined-behavior and thread sanitizers both pass this worker test with
empty diagnostic stderr. Those results cover this target, not the whole repo.

## 5. Reference-host resource measurements

The new benchmark runs the real worker with a real steady clock and a synthetic
stationary source at 200 Hz. Its model matches the current supported-noise
settings; the benchmark regression verifies that match. It measures through
consumer receipt, records queue/dequeue and per-query work separately, and uses
the worker thread CPU clock for **compute CPU**, rather than calling the query
handler's short runtime the cost of all event processing.

Two fixed five-second trials, **1,001 scheduled/consumed queries each**:

| WSL host load | Query-to-consumption p99 | Worker compute CPU, one core | Process peak RSS |
| --- | --- | --- | --- |
| Idle | 906 us | 3.061% | 7,467,008 bytes |
| Two synthetic busy CPU threads | 630 us | 2.538% | 7,585,792 bytes |

Both have zero missing/rejected posts, deadline misses, invalid results or
overflows. Peak pending queue is four, retained history 52. These short runs
do **not** show CPU load improves performance: host scheduling/frequency noise
can differ between trials. Compute CPU excludes worker waiting/queue-lock
overhead; process RSS is not isolated worker heap. No Pi, sensor driver,
network, actual sim-idle/sim-walk load or production telemetry serialization is
included. This is promising reference-host development evidence, not target-host
or long-soak qualification.

## 6. Next delivery decision

The next concrete step is to prepare the **frozen independent B4 launch**:

1. Freeze candidate, noise/motion distributions, scorer, worker, build and
   settings hashes. Scope is the explicitly declared synthetic point profile,
   not unknown physical filtering/calibration/clock behavior.
2. Predeclare at least 400 independent trajectories per noise regime, motion
   strata, balanced post-startup time strata and one coverage query per trial.
   Do not use these development seeds or adaptively extend until green.
3. Complete the launch/scorer negative controls, including identical-input
   ambiguity behavior and unsupported source/timing declarations. Retain finite
   withheld outputs, failed trials and every scheduled denominator.
4. Execute once. Keep accuracy, availability, coverage, useful region limits,
   faults and resource evidence separate. A miss means new development/version,
   not regrading the same held-out data or loosening a target.
5. Only after required software passes, integrate a default-off observe-only
   worker with production telemetry/visualiser and relevant runtime regression.
   The new test-local worker is reusable groundwork, not completion of B5.

Relative displacement accuracy is already scored; temporal displacement
uncertainty remains unclaimed. Simulator/driver mismatch and long-soak evidence
must retain their actual scope when moving to runtime/simulation consumption.
Physical qualification/control stays deferred and requires separate authority.

Machine evidence:
[envelope/worker checkpoint](testing-baselines/hardware/practical-probabilistic-envelope-worker-2026-11-03.json).
Artifacts: `/var/tmp/practical-probabilistic-b1-20261103/`, especially
`envelope-07/`, `worker-09-{idle,cpu-load}.json`, `worker-10-*`, and the selected
regression XML. Previous archives, frozen gates and protected adapter/scorer/v16
remain unchanged.

The final selected regression passes **27/27 CTests in 40.79 s**. This is not a
full server/locomotion verification. The 23-source B0 reuse ledger still verifies;
the current-time estimator executable is byte-identical to the preceding
reference/fault checkpoint. The new behavior is in generator development
families and test-local lifecycle/worker code, not a retuned estimator or a
production plant change.
