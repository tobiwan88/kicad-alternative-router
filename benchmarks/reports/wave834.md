# Wave 8.34 — Reuse the target grid for temporary avoidance

## What changed upstream

On 2 January 2027 the [npm registry](https://www.npmjs.com/package/@tscircuit/capacity-autorouter/v/0.0.1192) listed 0.0.1192 as latest. The [GitHub release commit](https://github.com/tscircuit/tscircuit-autorouter/commit/a663b5945bef98c0cc0fe20a7ead2ad60b6f84e0) dates to 23 December. The package reports a different gitHead. After checking the tarball against the registry SHA-512 digest, I compared the three files below with the published source map. All three matched. Both the package and [repository](https://github.com/tscircuit/tscircuit-autorouter/blob/a663b5945bef98c0cc0fe20a7ead2ad60b6f84e0/LICENSE) include the MIT license. This change uses existing Rust primitives and adds no third-party code.

| Source | Finding | Decision here |
| --- | --- | --- |
| [Negotiation](https://github.com/tscircuit/tscircuit-autorouter/blob/a663b5945bef98c0cc0fe20a7ead2ad60b6f84e0/lib/solvers/NegotiatedRoutingSolver/negotiate.ts) | Recording a net’s own occupancy contribution avoids removing and restamping it during conflict checks. | Reuse only the static geometry of one repair target. Eviction and rollback can change live copper on every search. |
| [Terminal access](https://github.com/tscircuit/tscircuit-autorouter/blob/a663b5945bef98c0cc0fe20a7ead2ad60b6f84e0/lib/solvers/NegotiatedRoutingSolver/terminalAccess.ts) | A surface flood collects up to 16 drill sites and can find a reachable sibling pin. | Our [axial candidates](../../crates/router-cpu/src/pipeline/retry/axial.rs) count legal trace landings. Several landings can lead to the same blocked pocket. A useful next test is to rank evictions by newly reachable exits on Raiden’s `/EN`. |
| [Off-grid drills](https://github.com/tscircuit/tscircuit-autorouter/blob/a663b5945bef98c0cc0fe20a7ead2ad60b6f84e0/lib/solvers/NegotiatedRoutingSolver/PadDrills.ts) | With via-in-pad enabled, a filled via can stay centered on a round pad while wire search stays on the lattice. | Raiden’s U1 pad 4 on `/EN` is a 0.8 × 0.2 mm rounded rectangle on 0.4 mm pitch. Keep its via mask. The board does not establish a filled-via process. |

## Recent papers

- [PCBWorld v6, 27 December 2026, pp. 26–29](https://arxiv.org/pdf/2607.05915v6#page=26) reports clean-pass fractions of 0.01 and 0.02 for OrthoRoute on D2 and D3-A, versus 1.00 and 0.80 for Freerouting 2.1.0. That OrthoRoute setup used a fixed 0.4 mm pitch as implicit spacing, which cannot encode heterogeneous netclass clearances. The study does not isolate a single cause of the failures. Keep the per-profile pad masks and verify the resulting board in KiCad.
- [PCBRouteAgent v2, November 2026](https://arxiv.org/abs/2611.08175v2) preserves accepted routes while revising local guides from structured failures. Its authors report 94.9% clean pass on D3-A and 40% on D3-C. Our [joint trial](../../crates/router-cpu/src/pipeline/retry/escape_repair.rs) already receives the failed pad pair. That information suffices to add temporary exclusions without changing other targets or calling a model.
- [Selecting Nets to Rip Up and Reroute via SAT, TCAD May 2026](https://www.cse.cuhk.edu.hk/~byu/papers/J166-TCAD2026-SATRoute.pdf) uses conflict sets to select a subset of nets for VLSI global rerouting. A PCB trial still has to restore every displaced branch and pass the plane guard. Test selective exit ranking before adding a SAT dependency.

These papers use different boards, engines and budgets. This is a source comparison with tscircuit and a local A/B test against [Wave 8.33](wave833.md). Neither tscircuit nor Freerouting was timed here.

## Implementation

When reconnecting a displaced branch fails, the router can retry the target while avoiding the failed branch’s pads. Previously this rebuilt the outline, planes, pad ownership and via masks. The [grid lookup](../../crates/router-cpu/src/pipeline/retry/roi/grid.rs) now uses [clone_clean](../../crates/grid-core/src/grid/cells.rs) on a warm target grid, applies the exclusions to that private copy and discards it after the trial. A cold masked attempt still builds a temporary grid. Unmasked lookups borrow the original. Reconnects never borrow a target grid.

Only opt-in QFN repair creates this cache. Each target retains at most 600,000 cells per pitch. Temporary copies consume additional memory during search. The [regression test](../../crates/router-cpu/src/pipeline/retry/roi/tests.rs) compares cold, warm and uncached paths at 75 and 50 µm, reverses the endpoints, checks both original masks and reruns the direct route.

## Local cost

A temporary release-mode probe used the regression fixture above and a 900 µm avoidance zone around pad 2. It timed [grid lookup](../../crates/router-cpu/src/pipeline/retry/roi/grid.rs), mask application and disposal of the temporary grid with the cache absent or already populated. Each measurement is the median of nine alternating batches of 100 calls. These figures exclude the initial cache fill, path search and DRC.

| Grid pitch | Cells | Rebuild per call | Warm copy per call | Ratio |
| --- | ---: | ---: | ---: | ---: |
| 75 µm | 29,160 | 310.40 µs | 74.86 µs | 4.15× |
| 50 µm | 65,448 | 660.94 µs | 161.80 µs | 4.08× |

The savings on this small fixture are 0.24–0.50 ms per eligible retry. Many trials never reach this branch. For example, on Raiden with both options, five of the six `/EN` trials failed to route the target itself. Only one failed during reconnection.

## Board verification

The parent was `d0dc0b7`. The [Wave 8.29 setup](wave829.md#verification) used corpus copies, automatic backend and portfolio, heuristic policy, 16 iterations and window optimization. QFN means `--p6-qfn-repair`. Contacted adds `--p6-plane-contacted-only`, which allows detached fill without a copper contact. Both remain disabled by default.

| Board | Mode | Opens | DRC errors | Vias | Wire (mm) | Clean |
| --- | --- | ---: | ---: | ---: | ---: | :---: |
| Raiden | Default | 7 | 0 | 221 | 963.591 | No |
| Raiden | QFN | 6 | 0 | 225 | 988.085 | No |
| Raiden | QFN + contacted | 2 | 0 | 241 | 1079.725 | No |
| RP Micro | Default | 18 | 7 | 74 | 490.409 | No |
| RP Micro | QFN | 18 | 7 | 74 | 490.409 | No |
| RP Micro | QFN + contacted | 17 | 7 | 75 | 495.196 | No |
| Glasgow | QFN | 54 | 4 | 631 | 3312.534 | No |
| Tier 1 | Default | 0 | 0 | 27 | 368.147 | Yes |
| Tier 1 | QFN | 0 | 0 | 27 | 368.147 | Yes |
| Bunny | QFN | 0 | 0 | 487 | 3010.009 | Yes |

The [KiCad 10.0.7 wrapper](../../scripts/kicad_route_e2e.py) refilled zones, ran all DRC severities and separately checked drill overlaps. Every configuration had zero hole warnings, overlapping drills, KiCad starved thermal errors, strict-plane foreign segments and constraint violations. The router still flags five potential thermal issues on Raiden and 28 on RP Micro. No differential pairs, length groups or impedance solutions were requested.

Raiden with both options still has two opens (`/EN` and `+3.3V`), two isolated copper warnings on front `+3.3V` fill and a dangling `XTAL_N` warning. RP Micro retains six courtyard overlaps and one footprint type mismatch. Glasgow retains four footprint type mismatches. Only Tier 1 and Bunny pass cleanly.

The [independent pad check](../check_pair_pads.py) compared all ten candidates with saved Wave 8.33 boards after refill. Connected pad UUID groups, per-net copper inventories, locked copper, winning arms, repair diagnostics and KiCad error and warning sites matched. The count of via centers inside SMD pad polygons remained two on Raiden, two on RP Micro, one on Glasgow, zero on Tier 1 and nine on Bunny. This excludes annular-ring overlap checks. Bunny still has two track-to-via centering warnings. Clean pass requires zero opens and errors, and can include warnings.

## Repeated measurements

Each release build ran three times per board on Apple M4 with both options. The candidate ran first in the first pair and the parent ran first in the other two. All timing runs were serial. Router wall time excludes board preparation and verification. Peak RSS is macOS child-process usage and may omit GPU allocations.

| Board | Build | Router times (s) | Median (s) | Median peak RSS (MiB) |
| --- | --- | --- | ---: | ---: |
| Raiden | 8.33 | 10.621, 10.323, 10.441 | 10.441 | 369.4 |
| Raiden | 8.34 | 10.128, 10.292, 10.258 | 10.258 | 410.2 |
| RP Micro | 8.33 | 5.193, 5.220, 5.295 | 5.220 | 135.7 |
| RP Micro | 8.34 | 5.059, 5.203, 5.038 | 5.059 | 133.0 |

All twelve timed outputs matched their respective references for pad groups, copper, via-in-pad sites and DRC summaries. Median time fell 1.8% on Raiden and 3.1% on RP Micro. Median peak RSS rose 40.8 MiB on Raiden and fell 2.7 MiB on RP Micro. The retained grid limit stayed fixed. Peak process memory includes allocations from all active portfolio arms. Three runs cannot establish the cause of the RSS change or a general routing speedup. The 10× goal against Freerouting remains unverified.

Formatting, workspace Clippy with warnings denied, 465 Rust tests, 63 script tests and 72 benchmark tests passed. Cargo still flags the existing `block 0.1.6` dependency for future incompatibility.
