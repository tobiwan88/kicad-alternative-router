# Wave 8.9 — independent thermal anchors

The experimental `--thermal-anchor` pass looks for an outer through-hole thermal with exactly the required number of visible spokes and at least one unsupported island. A second pad must be reachable through copper without traversing the target pad. Search within 8 mm for a full-stack via reaching that copper on another layer. Reject intersections with modeled spoke envelopes and pads. Check the via definition against every layer name. Test at most four spaced candidates per site and eight transactions per strategy. Accept at most one via after the target clears and the plane guard preserves the other sites and pad partitions.

## Why restrict the search?

On prepared crabby_1s the first portfolio pilot spent one extra GND via at J3.SH. Rust predicted 45 thermal faults instead of 46. KiCad still reported the same four UUID pairs after refill. Neither prioritizing pads with zero spare spokes nor checking the via span and spoke envelopes alone prevented this fallback. The final pass excludes pads with spare spokes.

Instrumented diagnostic builds counted 548 overlapping raster points within 3 mm of J6.4 and 577 within 8 mm. Zero candidates survived the combined eligibility checks in either search. The counts do not identify which clearance or geometric constraint rejected a point. They also cannot establish that the continuous geometry is unroutable.

## Reproduction

Use the [Wave 8.7 commands](wave87.md) with `--router-arg=--thermal-anchor` and fresh disposable output paths. Keep the trace option for identity mapping. Compare each output to its own Wave 8.7 control after KiCad refill. These are development diagnostics with trace overhead, excluded from speed claims.

| Strategy | Opens | Thermal errors | Other errors | Drill overlaps | Vias | Wire mm |
|---|---:|---:|---:|---:|---:|---:|
| split_plane_6 | 6 | 5 | 0 | 0 | 451 | 2131.773 |
| Eight-iteration portfolio | 3 | 4 | 0 | 0 | 463 | 2311.211 |

One release run per strategy after restricting the target set. Both failed clean pass. Independent KiCad comparisons found no lost pad groups, changed locks, net copper differences or changed thermal identities relative to the respective controls. The via pass remains disabled by default.

When both flags are set, `router_metrics.phase6.anchor_rejections` counts rejected placements by plane index, pad index and sorted combination of blocking objects. The segment index belongs to the in-memory DRC engine of this run. A trace beyond the fixed prefix still requires constraint and connectivity checks before moving it. Counts exclude candidates skipped for spacing and stop after four legal positions per site.

## Blocker audit

A fresh release portfolio run reproduced all four thermal UUID pairs, three opens, zero overlaps and unchanged copper. For the J6.4 front zone all 577 rejected positions included a trace outside the fixed prefix. Of those, 326 had additional blockers and 251 had only trace conflicts. Grouped by distinct trace count from one through seven, the latter yielded 8, 70, 75, 61, 19, 10 and 8 positions. All eight single-trace positions referred to the same segment within this run. No claim of movability follows from the ID.

Next evaluate a transaction combining one local detour and one via only when a single eligible trace is the sole blocker. Recompute the candidate on the displaced geometry. Require legal replacement geometry, preserved displaced-net pad groups, preserved plane guard and exact KiCad identity improvement. A failed trial must undo both edits. Never persist the segment index as a targeting rule.
