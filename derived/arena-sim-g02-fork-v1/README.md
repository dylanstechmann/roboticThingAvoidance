# G02 fixed-rail fork acquisition

**The frozen fork missed the acceptance thresholds.** The reserved run completed 7/20 physical exchanges and finished 18/20 missions. An AI agent ran these Godot 4.7.2 and Jolt simulations of the existing fork on fixed 14 mm rails. Owner review and physical validation are pending.

The archive contains compressed benchmark JSON and the raw static-grid log. `configuration.json` records the frozen controller revision, Godot executable digest, commands and CPU sets. `summary.json` records false parks, tips, bailout counts, reason codes and test gates as well as the counts below.

## Full missions

Completed physical exchange requires a controller result of `done` and retained blue pickup credit. The pickup-credit column also counts physically scored pickups when the controller bailed out.

| Run | DONE | Completed physical exchange | Physical pickup credit | Mean score / 390 | LV | Exchanges by support class | Pickup failures by class |
| --- | ---: | ---: | ---: | ---: | ---: | --- | --- |
| `baseline-101` | 1/1 | 0/1 | 0/1 | 270.00 | 0 | one rail 0/1 | stage_skew 101 |
| `baseline-reserved-1` | 5/5 | 1/5 | 1/5 | 280.00 | 0 | both rails 1/2, no rails 0/1, one rail 0/2 | stage_skew 100, 101, 103, 104 |
| `baseline-reserved-2` | 5/5 | 2/5 | 2/5 | 288.00 | 0 | both rails 2/3, no rails 0/2 | stage_skew 100, 101, 104 |
| `baseline-reserved-3` | 5/5 | 3/5 | 3/5 | 296.00 | 0 | both rails 2/2, no rails 0/1, one rail 1/2 | stage_skew 100, 101 |
| `baseline-dev-repeat-1` | 5/5 | 4/5 | 4/5 | 306.00 | 0 | both rails 3/4, one rail 1/1 | stage_skew 123 |
| `baseline-dev-repeat-2` | 5/5 | 4/5 | 4/5 | 306.00 | 0 | both rails 3/4, one rail 1/1 | stage_skew 123 |
| `baseline-dev-repeat-3` | 5/5 | 4/5 | 4/5 | 306.00 | 0 | both rails 2/3, one rail 2/2 | stage_skew 123 |
| `final-dev-repeat-1` | 5/5 | 3/5 | 3/5 | 296.00 | 0 | both rails 3/4, one rail 0/1 | stale_estimate 123, unclassified 122 |
| `final-dev-repeat-2` | 5/5 | 3/5 | 3/5 | 296.00 | 0 | both rails 3/4, one rail 0/1 | stale_estimate 123, unclassified 122 |
| `final-dev-repeat-3` | 5/5 | 3/5 | 3/5 | 296.00 | 0 | both rails 3/4, one rail 0/1 | stale_estimate 123, unclassified 122 |
| `baseline-nominal-fork` | 5/5 | 5/5 | 5/5 | 312.00 | 0 | both rails 5/5 | — |
| `baseline-rail-wedge` | 2/5 | 2/5 | 2/5 | 271.00 | 0 | both rails 1/2, one rail 1/3 | unclassified 121, 123, 124 |
| `baseline-floor-mandrel` | 5/5 | 5/5 | 5/5 | 296.00 | 0 | no rails 5/5 | — |
| `final-nominal-fork` | 5/5 | 5/5 | 5/5 | 307.00 | 0 | both rails 5/5 | — |
| `final-rail-wedge` | 2/5 | 2/5 | 2/5 | 271.00 | 0 | both rails 1/4, one rail 1/1 | unclassified 121, 123, 124 |
| `final-floor-mandrel` | 5/5 | 5/5 | 5/5 | 296.00 | 0 | no rails 5/5 | — |
| `final-development-full` | 39/40 | 15/40 | 19/40 | 282.88 | 0 | both rails 10/21, one rail 5/19 | rail_bind 131, 135, 136, 137, 139, 142, 143, 148, 159, stale_estimate 123, 125, 126, 128, 133, 144, 145, 152, 158, unclassified 122, 147, 150 |
| `final-development-half` | 38/40 | 31/40 | 31/40 | 301.00 | 0 | both rails 26/35, one rail 5/5 | floor_limit 156, rail_bind 127, 130, 139, stale_estimate 126, 144, 145, 149, unclassified 150 |
| `final-reserved` | 18/20 | 7/20 | 8/20 | 278.50 | 0 | both rails 5/9, one rail 2/11 | rail_bind 100, 105, 106, 108, 109, 111, 119, stale_estimate 103, 104, 117, 118, unclassified 110 |

The three baseline rows on seeds 100–104 record run-to-run variation. The previously published 1/5 pickup result remains historical evidence. The final rows on seeds 120–124 are variability repeats. The reserved range 100–119 was run once after freeze.

The baseline support classifier uses Jolt contact reports. A calibrated 1.5 mm downward probe supplies the frozen support classes because the contact manifold can omit a rail. Each frozen report retains the manifold counts for inspection.
The physical perturbation digests match for 25/25 paired seed and configuration combinations. The digests use the same Variant encoding across the archive.

## Static acquisition

| Settled fixture support | Acquired | Cases |
| --- | ---: | ---: |
| both rails | 15 | 15 |
| one rail | 8 | 12 |
| no rails | 1 | 6 |

The 27 lateral/yaw cases acquired 23/27, the six off-end cases acquired 1/6 and the bare-floor negative control acquired 0/1.
The static traces recorded zero alignment entries outside the stage limits and zero sensed closes outside the pocket limits. The ground-truth trace recorded 9 close commands outside the physical pocket window.
After the forward camera loses sight of the tire, the software retains a briefly fresh position estimate. The tire can move under contact during that interval, particularly when it settles onto one rail or the floor.

## Virtual E04 controls

| Concept | Revision | Acquired | Retained | Released | Strict E04 |
| --- | --- | ---: | ---: | ---: | --- |
| `fork_and_54mm_gate_rails_14mm` | baseline | 22/50 | 22/22 | 17/22 | FAIL |
| `fork_and_54mm_gate_rails_14mm` | final | 21/50 | 21/21 | 17/21 | FAIL |
| `beveled_wedge_roller_scoop_bare_0mm` | baseline | 50/50 | 50/50 | 50/50 | PASS |
| `beveled_wedge_roller_scoop_bare_0mm` | final | 50/50 | 50/50 | 50/50 | PASS |
| `bore_mandrel_fork_bare_0mm` | baseline | 50/50 | 50/50 | 50/50 | PASS |
| `bore_mandrel_fork_bare_0mm` | final | 50/50 | 50/50 | 50/50 | PASS |
| `fork_and_54mm_gate_bare_0mm` | baseline | 9/50 | 9/9 | 2/9 | FAIL |
| `fork_and_54mm_gate_bare_0mm` | final | 9/50 | 9/9 | 3/9 | FAIL |

## Acceptance checks

- Same physical perturbations **passed**
- Zero oracle **passed**
- Control success and safety **passed**
- Control score no regression **missed**
- E04 no regression **missed**
- Stage and pocket guards **passed**
- Physical pocket seating **missed**
- Static grid **missed**
- Development **missed**
- Reserved **missed**

Run the verifier from this checkout to recompute the summary and compare the archived hashes.

```sh
python3 -B derived/arena-sim-g02-fork-v1/verify.py
```
