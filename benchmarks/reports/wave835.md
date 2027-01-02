# Wave 8.35 — Keep stitching vias out of QFN repair until signal retries finish

**Result.** With both experimental switches, Raiden used three fewer vias and 7.431 mm less wire. RP Micro gained one GND stitch at unchanged wire length. Neither board gained a clean pass. The [roadmap](../../docs/autorouter-roadmap.md) makes displaced-branch access the next completion test.

## Why change the order?

On Raiden a 600 µm +3.3V stitch at (113.6313, 122.7188) mm sat about 0.52 mm west of the end of U1 pad 4. The [blocker selector](../../crates/router-cpu/src/pipeline/retry/cage.rs) correctly excludes power planes from ordinary signal evictions. Once inserted, that via could occupy the signal escape for the entire repair pass.

The [stitch schedule](../../crates/router-cpu/src/pipeline/verify/planes/stitch.rs) now places island stitches after optional unrouted-signal retries and QFN repair when both `--p6-qfn-repair` and `--p6-plane-contacted-only` are enabled. The latter permits detached fill without a copper contact. Explicit `--p6-plane-reconnect` needs the stitched plane and retains the original order. Disabled stitching stays disabled. Return-path vias, clearance checks, pad policy, trial limits and defaults are unchanged. The [integration test](../../crates/router-cpu/src/plane/tests.rs) routes a split pour with a plane drop and checks both stitch counters and emitted via count with stitching enabled and disabled.

## Experiments on Raiden

- Before the change, five of the six `/EN` trials failed to route the target. An exploratory build tried all 15 single and paired evictions. Only evicting `Net-(U1-GPIO0)` and `GPIO2` let the target through. Reconnection failed. Reversing the order and inserting each of the other three candidates in all three positions also failed. The production trial budget stays bounded.
- Excluding stitch sites within 0.6, 0.9 or 1.25 mm of unresolved perimeter leads gave 237 vias, 1074.312 mm and two opens in each run. A hard exclusion can discard a necessary plane connection. Delaying the placement keeps the full set of legal sites available on the repaired board.
- Delaying only island stitching allowed `GPIO1` to connect directly. All six `/EN` trials then got past target search and failed to restore displaced copper. Raiden’s island-stitch count rose from 28 to 30 while total vias fell from 241 to 238. Internal thermal risk sites fell from five to four. KiCad still reports two isolated-fill warnings on the front +3.3V zone and one dangling `XTAL_N` track. Both `/EN` and U1.46 on `+3.3V` remain open.
- Delaying return vias, alone or with island stitching, removed the two isolated-fill warnings but added a dangling via. Both variants were rejected. A separate run enabling explicit plane reconnect alongside both switches reported zero plane reconnects and still had two opens.

## Verification

The parent was `a4f1543`. The [Wave 8.29 setup](wave829.md#verification) used corpus copies, automatic backend and portfolio, heuristic policy, 16 iterations and window optimization. The [wrapper](../../scripts/kicad_route_e2e.py) ran KiCad 10.0.7 with zone refill at all severities and an independent drill-overlap check.

| Board | Mode | Opens | DRC errors | Vias | Wire (mm) | Clean |
| --- | --- | ---: | ---: | ---: | ---: | :---: |
| Raiden | Default | 7 | 0 | 221 | 963.591 | No |
| Raiden | QFN | 6 | 0 | 225 | 988.085 | No |
| Raiden | QFN + contacted | 2 | 0 | 238 | 1072.294 | No |
| RP Micro | Default | 18 | 7 | 74 | 490.409 | No |
| RP Micro | QFN | 18 | 7 | 74 | 490.409 | No |
| RP Micro | QFN + contacted | 17 | 7 | 76 | 495.196 | No |
| Glasgow | QFN | 54 | 4 | 631 | 3312.534 | No |
| Tier 1 | Default | 0 | 0 | 27 | 368.147 | Yes |
| Tier 1 | QFN | 0 | 0 | 27 | 368.147 | Yes |
| Bunny | QFN | 0 | 0 | 487 | 3010.009 | Yes |

Across the ten configurations the [pad audit](../check_pair_pads.py) compared against saved Wave 8.34 boards. No connected pad group, locked copper or via-in-pad center changed. All eight unaffected configurations matched their previous copper inventories. Raiden and RP Micro retained two via centers each inside effective SMD pad polygons, Glasgow one, Bunny nine and Tier 1 zero. This check excludes annular-ring overlap. KiCad error and warning sites matched. RP Micro retains six courtyard overlaps, one footprint type mismatch and 28 internal thermal risk sites. Glasgow retains four footprint type mismatches.

All ten had zero hole warnings, overlapping drills, KiCad starved thermal errors, strict-plane foreign segments and constraint violations. No differential pairs, length groups or impedance solutions were requested. Three additional runs per board with both switches matched the initial Raiden and RP Micro results on pad connectivity, copper inventories, via-in-pad sites, DRC summaries and error and warning sites. The initial runs preceded extraction of the scheduling helper into a submodule. The three repeats used the final module layout. The two clean controls remain Tier 1 and Bunny. Some verification runs overlapped builds and tests. No timing or memory improvement is claimed.

Formatting, workspace Clippy with warnings denied, 467 Rust tests, 63 script tests and 72 benchmark tests passed. Cargo still warns of future incompatibility in `block 0.1.6`.
