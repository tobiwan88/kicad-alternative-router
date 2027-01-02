# Wave 8.37 — Reach the final repair pass across board families

**Decision.** Keep `--p6-final-masks` opt-in. The same scheduling change recovered three KiCad connections across two unrelated designs in three runs each. It added eight vias and 64.374 mm of wire in total. Neither design reached a clean pass.

## Why this experiment

Eight unresolved configurations in Wave 8.27 stopped after 13 repair rounds. Those runs had final masks disabled. With masks enabled on the parent revision, four unresolved boards in this experiment also stopped at round 13 with zero tasks reaching the masked pass. [Wave 7.3](wave73.md#w73e--final-scheduled-pass-only) had demonstrated a DDR5 gain by forcing a 13-round schedule, which also disabled the internal time limits.

The [repair loop](../../crates/router-cpu/src/pipeline/repair/mod.rs) now shares the first possible stall round between the stop check and the masked pass. Pending tasks use exact obstacle masks and full margins once, in pass 1 of round 13 or the configured last round if earlier. Normal masks return before displacement. A successful pass can keep repair going. Earlier timeouts can still skip the pass. No board names, new flags or extra budget are involved. A [two-layer test](../../crates/router-cpu/src/tests_parity.rs) separates a single net with an all-layer keepout and checks that its task reaches the pass before repair stalls.

## KiCad results

Both binaries used the flag with automatic portfolios. Queued counts refer to the winning arm on entry to the masked pass. DRC error counts stayed fixed. Only Tier 1 and Bunny had zero opens, zero errors and zero drill overlaps.

| Board | Layers | Queued | Opens before → after | DRC errors | Vias before → after | Wire before → after (mm) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Antmicro DDR5 | 6 | 12 | 12 → 10 | 0 | 280 → 284 | 899.523 → 929.164 |
| OpenJBOD | 4 | 2 | 2 → 1 | 11 | 262 → 266 | 2041.083 → 2075.816 |
| Raiden | 4 | 7 | 7 → 7 | 0 | 221 → 221 | 963.591 → 963.591 |
| RP Micro | 2 | 18 | 18 → 18 | 7 | 74 → 74 | 490.409 → 490.409 |
| Tier 1 | 2 | 0 | 0 → 0 | 0 | 27 → 27 | 368.147 → 368.147 |
| Bunny | 4 | 0 | 0 → 0 | 0 | 487 → 487 | 3010.009 → 3010.009 |

DDR5 connected `CS_N` and merged two GND components. OpenJBOD connected `/MCU/SPI0_MOSI`, leaving GND pad U1.19 isolated. [Wave 8.38](wave838.md) corrected the endpoint identification using refilled pad groups. Only these nets changed copper on the two boards. Both reached round 14. Two additional candidate runs per board reproduced the pad groups, copper inventories, via centers in SMD pads, DRC summaries and error and warning sites. Neither QFN option from [Wave 8.36](wave836.md) was enabled. Raiden and RP Micro retained their baseline copper.

OpenJBOD has two annular width and nine hole clearance errors. RP Micro has six courtyard overlaps and one footprint type mismatch. These count against clean pass. The router flagged two thermal risk sites on OpenJBOD, five on Raiden and 28 on RP Micro. KiCad reported zero starved thermal errors on the six boards.

## Two limits on generalization

**Plane connectivity.** Adding `--p6-plane-reconnect` once left DDR5 unchanged. On OpenJBOD the router recorded one reconnect, reduced `open_components_final` from 10 to 9 and added 1.188 mm of wire on `/+3.3vSB`. KiCad's refilled pad groups stayed identical. The unconnected item linked C9.2 in the main group to isolated U1.19. Compare the internal plane partition with KiCad on the specific pad group before expanding the repair search.

**Load sensitivity.** The table uses an isolated Bunny pair. The initial parent run overlapped a build and finished 13 PathFinder iterations with 481 vias and 2994.932 mm of wire. The initial candidate ran 14 iterations, gained one GND via center in an SMD pad and one track-centering warning relative to that parent. Both completed repair in one round, so neither reached the changed pass. In isolation both binaries ran 14 iterations and reproduced the initial candidate's copper, pads, warnings and via sites. [PathFinder](../../crates/router-cpu/src/pipeline/pathfinder.rs) checks elapsed time between iterations. This is a reason to compare equal work before drawing performance conclusions.

## Reproduction and safeguards

Build `router-cli` in release mode at `b7f1b24` and this revision. Use the same prepared copies and sidecars for both. Preserve ordinary zones and exclude TankSync. Run the following for each binary with separate output paths.

```sh
python3 scripts/kicad_route_e2e.py "$INPUT" --router-bin "$BINARY" \
  --backend auto --policy heuristic --threads 0 --portfolio 0 --max-iter 16 \
  --router-arg=--p6-final-masks --allow-drc-fail \
  -o "$OUT/routed.kicad_pcb" --report-json "$OUT/report.json"
```

The [pad audit](../check_pair_pads.py) found no lost pad groups or changed locks. Independent KiCad 10.0.7 DRC with `--refill-zones --severity-all` matched the wrapper counts. Error and warning sites matched in the six table pairs. Warning totals in table order were 0, 123, 8, 43, 0 and 23. Via centers within effective SMD pad polygons were unchanged at 0, 2, 2, 2, 0 and 9 respectively. This excludes annular-ring overlap.

All six pairs had zero hole warnings, overlapping drills, internal DRC violations, strict-plane foreign segments and constraint violations. No differential pairs, length groups or impedance solutions were requested. DDR5 connectivity alone gives no evidence of timing or coupling quality. A separate default HAN-RS485 diagnostic had zero opens, seven courtyard overlaps and three starved thermals. It remains outside the paired comparison.

Formatting, workspace Clippy with warnings denied, 470 Rust tests, 63 script tests and 72 benchmark tests passed. Cargo flagged future incompatibility in `block 0.1.6`. No speedup claim is made.
