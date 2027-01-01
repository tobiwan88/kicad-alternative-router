# Wave 8.30 — Reuse local grids during QFN repair

A CPU sample of Raiden showed the router recomputing outline distances while constructing local grids. Removing a neighboring trace changes which exits are legal, but leaves the board outline, pad masks and plane geometry intact.

The [local search](../../crates/router-cpu/src/pipeline/retry/roi.rs) now builds the 75 µm and 50 µm grids lazily, once per open target pair in `--p6-qfn-repair`. The two directions share the same bounding box and via policy. Each grid still has a 1.2 million cell limit. Both grids are released when the router moves to the next pair. Avoidance masks, displaced nets and coarse fallback pitches use separate grids. Each search regenerates its taps and A* state from the current copper. The trial budget, ordering, plane checks and default settings are unchanged.

[Regression tests](../../crates/router-cpu/src/pipeline/retry/roi/tests.rs) compare reused and fresh searches before, during and after a temporary trace removal. A second fixture forces an avoidance detour and checks both pitches and reverse routing.

## Measurements

The parent was `10d64d9`. Runs used an Apple M4, release builds, KiCad 10.0.7 and the [Wave 8.29 settings](wave829.md#verification) on corpus copies. Timings cover the router process only. The repeated cases enabled both `--p6-qfn-repair` and `--p6-plane-contacted-only`, which recovered the four connections in Wave 8.29.

| Board | Parent (s) | Wave 8.30 (s) | Time saved | Parent peak RSS (MiB) | Wave 8.30 peak RSS (MiB) |
| --- | ---: | ---: | ---: | ---: | ---: |
| Raiden | 11.382 | 10.655 | 6.4% | 416.1 | 530.4 |
| RP Micro | 9.056 | 5.862 | 35.3% | 117.6 | 136.1 |

The gain costs memory. The largest observed increase was 114.3 MiB on Raiden. The router retains up to two grids per active target while evaluating alternative branches. QFN repair remains opt-in.

The table uses median route wall time from three runs per version. The last two pairs ran in opposite orders through the same timing wrapper. Peak RSS is the higher macOS child-process reading from those two runs. It measures the router process and does not capture all GPU allocations. The first Raiden baseline was sampled for profiling. This small experiment supports a local timing comparison only.

## KiCad verification

| Board | Plane guard | Opens | DRC errors | Vias | Wire (mm) | Clean |
| --- | --- | ---: | ---: | ---: | ---: | :---: |
| Raiden | Standard | 6 | 0 | 225 | 988.258 | No |
| Raiden | Contacted | 4 | 0 | 226 | 1025.699 | No |
| RP Micro | Standard | 18 | 7 | 74 | 490.409 | No |
| RP Micro | Contacted | 17 | 7 | 75 | 495.121 | No |
| Glasgow | Standard | 56 | 4 | 627 | 3285.623 | No |
| Tier 1 | Standard | 0 | 0 | 27 | 368.147 | Yes |
| Bunny | Standard | 0 | 0 | 487 | 3010.009 | Yes |

With the standard guard, single route times changed from 11.11 to 10.38 s on Raiden, 8.53 to 5.83 s on RP Micro and 42.94 to 43.85 s on Glasgow. The Glasgow candidate overlapped workspace tests. The Tier 1 and Bunny comparisons used saved Wave 8.29 outputs as correctness controls.

The [KiCad wrapper](../../scripts/kicad_route_e2e.py) refilled zones, ran DRC at all severities and audited drills. The [pad audit](../check_pair_pads.py) compared net connectivity by pad UUID after another in-memory refill. Copper inventories, locked copper, via centers inside SMD pads, pad partitions, DRC summaries and non-timing phase 6 diagnostics matched the parent. Raiden retained GPIO35 under the standard guard, plus GPIO13 and GPIO5 with the contacted guard. RP Micro retained A0 with the contacted guard.

All seven configurations had zero hole warnings, overlapping drills, starved thermals, strict-plane foreign segments and constraint violations. No differential pairs, length groups or impedance solutions were requested. The same two boards passed cleanly. The experiment does not establish a speedup over Freerouting.

Formatting, workspace Clippy with warnings denied, 458 Rust tests, 63 script tests and 72 benchmark tests passed. Cargo flagged the existing `block 0.1.6` dependency for future incompatibility. The new local search module has 199 lines.
