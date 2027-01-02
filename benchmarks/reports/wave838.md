# Wave 8.38 — Prioritize pending pads in plane repair

**Outcome.** The opt-in plane reconnect pass stopped adding three unnecessary segments (1.188 mm) on OpenJBOD. No open count improved. The remaining GND connection needs a legal exit from U1.19.

## Which end is isolated?

The PM review identified a shared budget of eight attempts that could be spent on the first plane in net order. The research review checked pad groups independently after zone refill. On OpenJBOD the first KiCad ratsnest item, C9.2, belongs to the main 147-pad GND group. The second, U1.19, is isolated. The [previous report](wave837.md) now reflects that correction. The same [pad UUID check](../../scripts/pad_connectivity.py) found U1.46 isolated from 24 other +3.3V pads on Raiden, and J1.184 and J1.195 isolated from 111 GND pads on DDR5.

A temporary trace confirmed all four OpenJBOD strategies used all eight attempts on `/+3.3vSB` before reaching GND. KiCad already connected all 51 pads of that supply. The winning strategy's only pending task started at U1.19. The internal plane model correctly isolated that pad alongside several false positives.

## Decision and limits

[Finalization](../../crates/router-cpu/src/pipeline/verify/planes.rs) passes the source pad IDs of uncommitted tasks to [plane repair](../../crates/router-cpu/src/plane/reconnect.rs). Nets with pending sources go first, preserving order within each class. When a pending source forms a singleton in the current plane partition, [pair selection](../../crates/router-cpu/src/plane/reconnect_task.rs) considers pairs touching such singletons and starts there. Without any such source on the net it uses the usual nearest pairs. The eight-attempt cap, widths, clearance checks, rollback and defaults stay unchanged. These are internal estimates. On OpenJBOD the internal open-component count rose from nine to ten when the speculative connection disappeared. KiCad still found one open.

A trial that also evicted nearby signal branches failed to close the plane gap on OpenJBOD or Raiden. It was discarded. The next experiment recommended by both agents is to move a mutable signal via only when the move creates a legal full-width exit. On OpenJBOD the XIN and SDA via centers are 1.15985 mm apart. Subtracting their combined radii (0.6858 mm) and twice the 0.127 mm clearance leaves about 0.22005 mm for a 0.254 mm trace. A 50–100 µm move of SDA away from XIN is a hypothesis. Keep XIN fixed, preserve SDA and require a KiCad-confirmed GND merge before accepting the change.

## Verification

Use the [Wave 8.37 command](wave837.md#reproduction-and-safeguards) with `--router-arg=--p6-plane-reconnect` in addition to `--router-arg=--p6-final-masks`. Parent revision `8f01fed` supplied the saved DDR5 and OpenJBOD plane runs. Other parent runs used the same saved binary on corpus copies. Every comparison used the automatic portfolio and the same winning strategy per board. KiCad 10.0.7 ran with `--refill-zones --severity-all` and the wrapper checked drill overlaps separately.

| Board | Opens | Errors | Warnings | Vias | Wire (mm) | Clean |
| --- | ---: | ---: | ---: | ---: | ---: | :---: |
| OpenJBOD | 1 | 11 | 123 | 266 | 2075.816 | No |
| DDR5 | 10 | 0 | 0 | 284 | 929.164 | No |
| Raiden | 7 | 0 | 8 | 221 | 963.591 | No |
| RP Micro | 18 | 7 | 43 | 74 | 490.409 | No |
| Tier 1 | 0 | 0 | 0 | 27 | 368.147 | Yes |
| Bunny | 0 | 0 | 23 | 487 | 3010.009 | Yes |

Across the six pairs, pad UUID groups, locked copper, error and warning sites, and via centers inside SMD pad polygons were unchanged. The latter counts were 2, 0, 2, 2, 0 and 9 in table order. Only OpenJBOD's `/+3.3vSB` copper differed. Three candidate runs on that board matched. Both Bunny runs performed 14 PathFinder iterations. No timing comparison is claimed because some checks overlapped builds and tests.

Every pair had zero hole warnings, overlapping drills, KiCad starved thermal errors, internal DRC violations, strict-plane foreign segments and constraint violations. No differential pairs, length groups or impedance solutions were requested. The [regression fixture](../../crates/router-cpu/src/plane/tests/reconnect.rs) gives an earlier unroutable pour ten candidate pairs and a later repairable pour one. The pending source lets the later pour connect within the same budget. Formatting, workspace Clippy with warnings denied, 471 Rust tests, 63 script tests and 72 benchmark tests passed. Cargo still flags future incompatibility in `block 0.1.6`.
