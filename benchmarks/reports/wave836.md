# Wave 8.36 — Give the blocked branch first choice on a repeated QFN route

With `--p6-qfn-repair --p6-plane-contacted-only`, RP Micro connected `21_CS` in three consecutive runs. Opens fell from 17 to 16. The tradeoff was one more via (76 to 77) and 20.640 mm more wire (495.196 to 515.836 mm). Raiden still has two opens. The [roadmap’s first step](../../docs/autorouter-roadmap.md#work-in-order) remains open.

## What changed

The [joint repair trial](../../crates/router-cpu/src/pipeline/retry/joint.rs) routes a target after removing one or two mutable branches. When a branch fails to reconnect, the existing retry asks the target to avoid that branch’s pads. This sometimes produces exactly the original target route.

With QFN repair enabled, compare all appended segments and vias in order after rolling back and rerouting the target. If they match and the first branch failed, skip that duplicate reconnection. If a later branch failed, let it reconnect first. A changed target keeps the original order. The final attempt still routes the displaced branches before the target. Every successful trial must preserve the displaced pad groups and pass the plane guard. Failed trials roll back. Trial limits and defaults are unchanged.

On RP Micro, `16` failed to reconnect after `20_MISO`. Restoring `16` first let both branches reconnect alongside `21_CS`. Only these three nets and GND changed copper. Two regression tests cover retry order, skipping a duplicate failure and rejecting a partial restoration.

## Why Raiden still fails

All six `/EN` avoidance retries reproduced the initial target copper. Five had already failed on the first branch. In the sixth, restoring GPIO1 before GPIO0 still failed to restore both. U1.46 on `+3.3V` also remains open.

Diagnostic builds tried all 15 single and paired evictions, reversed branch order with a wider avoidance radius, reserved a legal GPIO0 fanout during target routing, and tried all six orders for GPIO0, GPIO1 and GPIO2 together. Reverse searches and alternate local pitches from 45 to 100 µm also failed to close the board. Each experiment ended with two opens, 238 vias and 1072.294 mm of wire. None of the extra searches shipped. The next test is to find distinct legal exits for both nets before committing to a target path.

## Verification

Starting from `97936a9`, use the [Wave 8.29 commands](wave829.md#verification) on corpus copies with the automatic backend and portfolio, heuristic policy, 16 iterations and window optimization. QFN means `--p6-qfn-repair`. Contacted adds `--p6-plane-contacted-only`. The [wrapper](../../scripts/kicad_route_e2e.py) checked drill overlap separately. KiCad 10.0.7 ran with `--refill-zones --severity-all` on both revisions. A clean pass requires zero opens, errors and overlapping drills.

| Board | Mode | Opens | DRC errors | Vias | Wire (mm) | Clean |
| --- | --- | ---: | ---: | ---: | ---: | :---: |
| Raiden | Default | 7 | 0 | 221 | 963.591 | No |
| Raiden | QFN | 6 | 0 | 225 | 988.085 | No |
| Raiden | QFN + contacted | 2 | 0 | 238 | 1072.294 | No |
| RP Micro | Default | 18 | 7 | 74 | 490.409 | No |
| RP Micro | QFN | 18 | 7 | 74 | 490.409 | No |
| RP Micro | QFN + contacted | 16 | 7 | 77 | 515.836 | No |
| Glasgow | QFN | 54 | 4 | 631 | 3312.534 | No |
| Tier 1 | Default | 0 | 0 | 27 | 368.147 | Yes |
| Tier 1 | QFN | 0 | 0 | 27 | 368.147 | Yes |
| Bunny | QFN | 0 | 0 | 487 | 3010.009 | Yes |

Across all ten configurations, the [pad audit](../check_pair_pads.py) found no lost pad groups or changed locked copper. Nine configurations retained identical copper inventories. Both combined configurations reproduced their copper, connectivity, DRC summaries and error and warning sites in two additional runs. No error or warning site changed from [Wave 8.35](wave835.md). Via centers inside SMD pad polygons were unchanged at two each on Raiden and RP Micro, one on Glasgow, nine on Bunny and zero on Tier 1. This test excludes annular-ring overlap.

Raiden with both options retains two isolated front-layer `+3.3V` fill warnings, a dangling `XTAL_N` track and four internal thermal risk sites. RP Micro retains six courtyard overlaps, one footprint type mismatch and 28 internal thermal risk sites. Glasgow retains four footprint type mismatches. Every configuration had zero hole warnings, overlapping drills, KiCad starved thermal errors, internal DRC violations, strict-plane foreign segments and constraint violations. No differential pairs, length groups or impedance solutions were requested.

Formatting, workspace Clippy with warnings denied, 469 Rust tests, 63 script tests and 72 benchmark tests passed. Cargo still reports future incompatibility in `block 0.1.6`. This experiment measures connectivity and route quality. It establishes no speed or memory improvement.
