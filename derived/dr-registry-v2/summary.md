# DR registry v2

2026-11-15. Agent-built, computer-only integration of the sealed oracle (`detection: "truth"`) and sensed (`detection: "sensed"`) recovery studies. The 1,280 `DR-sim-*` v1 entries are preserved unchanged; 1,280 `RS-sim-*` entries are transformed deterministically from `recovery-sensed-v1` and reuse the matching v1 route and blocker geometry.

Oracle and sensed runs are **distinct evidence streams**. Queries and statistics group by `(detection, recovery_behavior)` and never pool them into a single success rate. In particular, sensed `stall_stop` is a blind default-lane baseline, not the same planning semantics as oracle `stall_stop`; side-by-side counts are descriptive, not a controlled firmware comparison.

## Counts by detection and behavior

| detection | recovery_behavior | runs | recovered | recovered_contact | blocked | stopped | incomplete |
|---|---|---:|---:|---:|---:|---:|---:|
| truth | lateral_shift | 320 | 0 | 160 | 160 | 0 | 0 |
| truth | replan_lanes | 320 | 0 | 148 | 172 | 0 | 0 |
| truth | stall_stop | 320 | 0 | 148 | 172 | 0 | 0 |
| truth | auto | 320 | 0 | 148 | 172 | 0 | 0 |
| sensed | lateral_shift | 320 | 0 | 160 | 160 | 0 | 0 |
| sensed | replan_lanes | 320 | 0 | 139 | 181 | 0 | 0 |
| sensed | stall_stop | 320 | 0 | 160 | 160 | 0 | 0 |
| sensed | auto | 320 | 0 | 139 | 181 | 0 | 0 |

## Scenario side-by-side

Each scenario has 160 runs per detection stream (4 behaviors x 2 pose modes x 20 seeds). "Passed" is `recovered + recovered_contact`.

| scenario | truth passed | sensed passed | truth blocked | sensed blocked |
|---|---:|---:|---:|---:|
| low_mid | 0/160 | 0/160 | 160/160 | 160/160 |
| low_corner | 0/160 | 0/160 | 160/160 | 160/160 |
| high_mid | 0/160 | 0/160 | 160/160 | 160/160 |
| high_corner | 0/160 | 0/160 | 160/160 | 160/160 |
| low_mid_band | 142/160 | 136/160 | 18/160 | 24/160 |
| low_corner_band | 160/160 | 158/160 | 0/160 | 2/160 |
| high_mid_band | 142/160 | 144/160 | 18/160 | 16/160 |
| high_corner_band | 160/160 | 160/160 | 0/160 | 0/160 |

The negative corridor-spanning result is preserved: **0/640 passed and 640/640 blocked in each detection stream**. Sensing did not make a corridor-spanning guide-size blocker passable. These synthetic outcomes are not hardware or physical-trial evidence.

Owner physical observations are not copied into this package. They remain append-only in `derived/dr-registry-v1/physical-observations.json`. The robot and firmware have no read or write path to either registry; this package has no firmware access path.
