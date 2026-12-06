# Implementation Plan — DR registry v2 sensed integration

[Overview]

Integrate the sealed sensed-recovery rows into the computer-only DR lookup as `derived/dr-registry-v2/`. Preserve every `derived/dr-registry-v1/registry.json` oracle entry unchanged, transform every `derived/recovery-sensed-v1/rows.json` row deterministically, and keep the two detection streams separate in every aggregate. This is agent-run synthetic software work only: no vendor CAD, firmware access, hardware trial, physical observation, or owner-reviewed result is created or implied.

The completed sensed-recovery plan is archived at `docs/plans/implementation-plan-2026-11-07-recovery-sensed-history.md`. Sealed simulator sources, evaluators, and earlier derived packages remain read-only.

[Data contract]

- v2 contains 2,560 unique `schema: "dr-registry-v1"` simulation entries: 1,280 `DR-sim-*` rows with `detection: "truth"` and 1,280 `RS-sim-*` rows with `detection: "sensed"`.
- Each sensed row pairs on `(scenario, behavior, pose_mode, seed)` with its canonical v1 row. It inherits `route_segment` and `blocking`, maps `behavior` to `recovery_behavior`, sets `stop_reason: null`, and preserves measured outcomes, timing, contact, `replan_count`, `sensed_vehicles`, and `confirm_status`.
- Coverage per stream is 8 scenarios x 4 behaviors x 2 pose modes x 20 seeds (100–119).
- Owner observations remain only in the append-only `derived/dr-registry-v1/physical-observations.json`; none are copied into v2.
- The manifest seals all builder/input and registry/summary output SHA-256 values, records `access: "computer-only"` and counts by detection, and explicitly denies any robot/firmware read or write path.

[Files]

New files:

- `tools/build-dr-registry-v2.js` — built-in-Node-only seal checking, deterministic transformation, summary generation, and manifest generation. Exports `buildRows`, `renderSummary`, `buildPackage`, and `verifyUpstreamSeals` for read-only in-memory verification.
- `tools/verify-dr-registry-v2.js` — auto-discovered artifact, lineage, coverage, CLI/API, non-pooling, backward-compatibility, and temporary-observation verifier.
- `tests/dr-registry-v2.test.js` — focused Node tests for the verifier, filters, invalid values, non-pooling, and explicit v1 compatibility.
- `derived/dr-registry-v2/{registry.json,summary.md,manifest.json}` — generated sealed package.

Modified files:

- `tools/dr-registry.js` — default sim path becomes v2; physical path stays v1. Validation accepts the exact truth and sensed source contracts. `query` and CLI accept `--detection truth|sensed`; groups are keyed by `(detection, recovery_behavior)`, and stats includes `sim_entries_by_detection`.
- `docs/folder-breakdown.md` — inventory both new tools and their real tests; 153 tools with 23 explicit gaps.
- `PROJECT-STATUS.md` and `SESSION-STATE-2026-11-07.md` — record the package, measured outcomes, and full verification result.

No pinned simulator or evaluator file is modified. In particular, `derived/dr-registry-v1/`, `derived/recovery-v1/`, `derived/recovery-sensed-v1/`, `tools/evaluate-recovery-v1.py`, and `tools/evaluate-recovery-sensed-v1.py` remain byte-identical.

[Query semantics]

- `groups(rows)` iterates detections in `truth`, `sensed` order and then the existing behavior order. Every group carries `detection`, `recovery_behavior`, run/success counts, Wilson interval, and sorted precedent IDs.
- An unfiltered v2 auto query returns two 160-run groups for a side/x/geometry match, never one pooled 320-run group.
- A detection-filtered query returns one stream. An explicit `--sim derived/dr-registry-v1/registry.json` query remains backward-compatible: one `truth` auto group with 160 runs.
- Physical observations remain a separate return field and are excluded by a sim detection filter. `add-physical` writes only the caller-selected physical file.

[Measured result discipline]

The summary reports side-by-side behavior and scenario counts without favorable-direction assertions. Both streams retain 0/640 passed and 640/640 blocked on corridor-spanning scenarios. Band outcomes remain distinct: truth passes 604/640 and sensed passes 598/640. The sensed blind `stall_stop` semantics are not silently equated with oracle `stall_stop`.

[Testing]

1. `node tools/build-dr-registry-v2.js`; inspect counts and sample transformed entries.
2. `node tools/verify-dr-registry-v2.js` and `node tools/verify-dr-registry-v1.js`.
3. `node --test tests/dr-registry-v2.test.js tests/dr-registry-v1.test.js tests/folder-breakdown.test.js`.
4. Full `node tools/check-all.js`: expected 49 steps (one Node stage, 45 verifiers, two Python stages, and tree immutability), with no new untracked/temp artifacts.
5. Run secrets-guard on the worktree and staged diff. Create one local commit on `ai-orchestration`; do not push or alter `main` or world refs.

[Remaining follow-ups]

Real sensed recovery still awaits owner-selected/measured sensing and physical gates. This integration does not add firmware DR access, calibrate the near-face/ray/noise assumptions, establish hardware robustness, or replace owner review.
