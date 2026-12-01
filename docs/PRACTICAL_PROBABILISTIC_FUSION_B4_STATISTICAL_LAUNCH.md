# Practical fusion: frozen B4 statistical component

Date: 2026-11-03. Parent:
[practical probabilistic plan](PRACTICAL_PROBABILISTIC_FUSION_PLAN.md).
Previous: [envelope/worker evidence](PRACTICAL_PROBABILISTIC_FUSION_ENVELOPE_WORKER_PROGRESS.md).

**Historical protocol, superseded for future launches:** launch 01 was stopped.
The user subsequently capped future qualification at **200 trajectories total**
across all regimes. The design and commands below document the original launch,
not the next run. The tool now implements a separately versioned 200-total
design (`v2-200`, allocation 67/67/66); its tests reject v1 manifests rather than
resuming or regrading this stopped launch. Preserve the original manifest and partial evidence;
no new run is authorized by this documentation update. Accuracy/safety gates and
the Wilson threshold remain unchanged; report any insufficient confidence under
the smaller sample budget honestly.

## Scope and completion rule

This batch evaluates the reduced estimator's **synthetic accuracy, availability
and approximate-region coverage**, under the declared point-IMU / integrated-flow
/ range profile. It is one component of B4, not completion of all software
delivery, runtime admission or qualification of the physical sensors.

Even a passing component leaves `software_qualified`, `uncertainty_qualified`,
`hardware_qualified` and `control_authority` false. Full worker sim-load/soak,
runtime integration and physical calibration/timing remain separately scoped.
Relative displacement accuracy is included; temporal displacement uncertainty
is not claimed. The live server/defaults/robot are unchanged.

The pre-existing contract, accuracy targets, 95% region definitions, publication
caps and Wilson threshold are not modified. Low-level development scorer
outputs retain their original labels/false flags; the new wrapper is responsible
for this new independently frozen evaluation, not relabelling an old run.

## Frozen design

`hexapod-server/tools/practical_probabilistic_qualification.py` implements the
freeze, validation, one-shot execution and raw-artifact rescore.

- **1,200 independent trajectories**, 400 per existing noise regime.
- Twenty motion cases per regime, twenty replicates per case: all ten original
  nominal scenarios, three low-height cases, three high-height cases, three
  tilt/turn cases and rapid-changing translation.
- Each case samples all twenty post-startup time strata. The single coverage
  query is fixed at its stratum midpoint before the estimator runs. There are
  twenty independent coverage queries per time stratum per noise regime.
- All 2,401 scheduled queries and startup records remain in every 12-second
  trial. Each output's accuracy/availability and all 401 ten-second displacement
  windows are checked; missing or wrong-time finite estimates cannot improve
  the denominator.
- New domain-separated seeds are fixed in the manifest, checked for collisions,
  and mixed in execution order without using errors/status. Previously scored
  development seeds are not repurposed as held-out evidence.
- Sources, contract, candidate executable, build flags, host/compiler/Python and
  the policy are checksummed before launch. A dependency cannot be omitted from
  the ledger. No candidate retuning is allowed during this evaluation.
- The manifest fixes two execution workers, a 30 s timeout per child and a
  20 GiB artifact budget with 2 GiB free-space reserve. The raw footprint is
  expected to be about 11 GiB. These are harness resource safeguards, not new
  physics/estimator acceptance thresholds.
- The output directory is fixed at freeze time, exclusive and outside the
  source tree. A failed or interrupted run cannot silently retry in the same
  directory or redirect that frozen run elsewhere. Checksums are reproducibility
  guards, not a cryptographic signature against someone rewriting every record.

Candidates receive only public profile metadata, already-delivered events and
scheduled queries over stdin. References, seed/scenario/variant/noise-regime
labels and the selected coverage query remain on the scoring side.

## Scoring and failure handling

Every trial gets a receipt binding its frozen specification, raw inputs,
stdout/stderr and output hashes. A child timeout, invalid output or failed trial
is retained. It cannot disappear from the 400-trajectory coverage denominator.
All required trials are attempted; a green partial prefix is not a pass.

The final completion seal lists every expected receipt hash. Independent
rescoring reopens raw outputs and the complete input/reference schedule without
rerunning the candidate. It recomputes metrics through the same tested independent
scorer and rejects disagreement with stored summaries. Altered raw artifacts,
wrong child binary, missing queries/receipts, repeated trials, changed seeds,
changed scoring time, source drift or extra unmanifested trials fail closed.

Coverage is one Bernoulli outcome per independent trajectory, output and regime,
not thousands of correlated ticks. Unavailable selected queries count as zero.
The one-sided 95% Wilson lower bound must be at least 0.90 separately for height,
joint planar velocity and tilt in each regime. Every trajectory must also meet
the unchanged accuracy, availability, completeness and integrity checks; pooling
cannot conceal a failed motion case. A missing completion seal prevents a pass
even if the available summaries look green.

The result is named `statistical_component_pass`. It is deliberately not an old
bounded-admission flag or a control permission. A miss requires preserved failure
evidence and new prospective development/version, not wider intervals, fewer
trials, a second attempt on the same data or an enlarged seed count until green.

## Qualification-harness negative controls

The new suite has fourteen cases. It exercises frozen motion/noise/time strata,
seed uniqueness, changed sources/binary/policy/denominators, false authority,
public/truth separation, actual-child raw rescore, withheld selected-query
coverage, missing queries, excessive covariance, old-exposure/late results,
raw/summary corruption, duplicate trajectories, partial/failed cases, one-shot
destination and statistical-pass-without-control semantics.

An additional startup alias diagnostic feeds identical public packets to the
current estimator and verifies identical means/covariances for opposite physical
histories from the preserved exact alias construction. The new diagnostic uses
the 160 ms startup query; it is **not a retiming or regrading of the frozen
162 ms / 0.1305 m/s proof**, whose existing independent regression remains intact.
The extra probe has 0.162 m/s separation, produces the same estimate for both,
and does not publish valid startup outputs. This is an assumption stress, not
one of the nominal qualification trials or a claim to solve identifiability.

## Commands

From `hexapod-server/`, use a new launch ID and unused external paths:

```sh
python3 tools/practical_probabilistic_qualification.py freeze \
  --launch-id practical-probabilistic-b4-20261103-01 \
  --directory /var/tmp/practical-probabilistic-b4-20261103-01 \
  --output /var/tmp/practical-probabilistic-b4-20261103-01.manifest.json
python3 tools/practical_probabilistic_qualification.py validate \
  --manifest /var/tmp/practical-probabilistic-b4-20261103-01.manifest.json
python3 tools/practical_probabilistic_qualification.py run \
  --manifest /var/tmp/practical-probabilistic-b4-20261103-01.manifest.json \
  --directory /var/tmp/practical-probabilistic-b4-20261103-01
python3 tools/practical_probabilistic_qualification.py score \
  --manifest /var/tmp/practical-probabilistic-b4-20261103-01.manifest.json \
  --directory /var/tmp/practical-probabilistic-b4-20261103-01
```

`freeze` writes an exclusive manifest; it does not execute held-out trajectories.
`run` executes the frozen set once, seals all receipts, rescores raw artifacts
and writes the result. `score` is a read-only verification/rescore, not another
execution or fresh statistical experiment. Preserve any failure/incomplete log.

The launch/result checkpoint will record source/archive/manifest hashes, the
full denominators and decision. Physical work remains deferred.

## Launch 01 preflight

The qualification setup passed **28/28 selected CTests** (45.95 s), including
the fourteen new harness negative controls. The candidate executable remains
unchanged; the shared independent scorer was factored to permit read-only raw
rescoring without another candidate execution. Previous scorer sources and
evidence remain in their earlier archives.

The manifest is frozen at
`/var/tmp/practical-probabilistic-b4-20261103-01.manifest.json`, canonical payload
SHA-256 `341da0669514c63a54badc217fcf438a4b8e7f33ef6433e351d6b229c2bad9a8`.
Its seeds have zero overlap with the **196 distinct visible development seeds**
in 227 prior local development manifests. This is a checked local inventory,
not a claim to know every seed ever used outside the recorded project.

The pre-execution source/build/candidate/manifest snapshot is
`/home/volly/pico/hexapod-evidence/practical-probabilistic-b4-statistical-launch-20261103-01.tar.gz`,
SHA-256 `bfd6f3188b4ac98438cdfbb3189a80524aeadb1fed99e2df524a49cae6e4021c`.
It was created before launching candidate trials. The frozen directory is
`/var/tmp/practical-probabilistic-b4-20261103-01`; progress, failures and raw
artifacts stay there. A complete trial count is not a passing result: await the
completion seal, independent raw rescore and per-regime gates.

[Launch checkpoint](testing-baselines/hardware/practical-probabilistic-b4-launch-2026-11-03.json).
No software/physical/control flag is enabled by this launch.

## Launch 01 stopped — 2026-11-03

Stopped following the user's concern about disproportionate time/cost. The
runner exited after interruption and preserved `incomplete.json`, reporting
350 completed receipts. Raw artifacts and the original frozen manifest remain
in place. There is no completion seal or qualification result; this partial
prefix is not an admission and must not be reused as a fresh held-out set.

The 1,200-trial campaign is retired, not a routine development requirement.
The next proposed direction is a small fixed engineering screen and
default-off observe-only integration, with qualification capped at 200 total
trajectories and reserved for a stable implementation. Acceptance thresholds and production
authority are unchanged. No replacement large run was launched.
