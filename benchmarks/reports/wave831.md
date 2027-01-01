# Wave 8.31 — Bound QFN grid retention and simplify A* bookkeeping

Wave 8.30 cached both local grids while rerouting nearby traces. On Raiden, retaining those grids cost memory. This wave keeps the same search pitches and the same 1.2 million cell search limit.

The [local grid cache](../../crates/router-cpu/src/pipeline/retry/roi.rs) retains up to 600,000 cells per pitch for a single target. A larger grid is built at the requested resolution, used once and released. Two cached grids together can hold at most 1.2 million cells. This bounds retained cells per target. Temporary grids, the number of routing profiles and concurrently active portfolio arms also affect peak process memory.

The [A* buffers](../../crates/router-cpu/src/types/astar.rs) start with zeroed storage. A cell’s score and parent are valid only after the current search has visited it. Seeds explicitly set their parent to the end-of-path sentinel. Generation stamps need a full clear only when the counter wraps. Both CPU searches now share the same operation to close a cell once and count it. Failed repairs read that count directly, saving a scan of the entire grid.

The [grid test](../../crates/router-cpu/src/pipeline/retry/roi/tests.rs) routes a 631,688-cell region at 50 µm, compares its path with an uncached search and checks that the smaller 75 µm grid stays cached. The [search tests](../../crates/router-cpu/src/search/tests_access.rs) compare paths and cell counts with stale scores, stale parents and counter wraparound. An early return before the next search still reports zero visits.

## Method

The baseline was `854f6e0`. The builds used the Rust release profile on Apple M4 with KiCad 10.0.7. The [Wave 8.29 settings](wave829.md#verification) used corpus copies, automatic backend and portfolio selection and 16 maximum iterations. The [wrapper](../../scripts/kicad_route_e2e.py) ran KiCad DRC at all severities after zone refill and checked drill overlaps separately.

The timing set used `--p6-qfn-repair --p6-plane-contacted-only`. Each version ran three times per board in separate processes. The candidate ran first in the first pair and the parent ran first in the remaining two pairs. All six pairs ran serially without concurrent builds or tests. The wrapper measured router wall time, excluding board preparation and verification. Peak RSS came from macOS child-process resource usage. It does not account for all GPU memory.

## Repeated results

| Board | Build | Median time (s) | Median peak RSS (MiB) | Highest RSS (MiB) |
| --- | --- | ---: | ---: | ---: |
| Raiden | 8.30 | 10.359 | 534.1 | 573.6 |
| Raiden | 8.31 | 10.846 | 433.0 | 442.0 |
| RP Micro | 8.30 | 6.017 | 133.1 | 138.2 |
| RP Micro | 8.31 | 6.022 | 131.4 | 136.4 |

Raiden’s median peak RSS fell 18.9% at a cost of 0.487 seconds per route (+4.7%). Rebuilding large grids can cost time. RP Micro’s median time changed by five milliseconds and its median peak RSS fell 1.7 MiB. The small sample does not establish a general speedup. QFN repair remains opt-in.

## Correctness

The [independent pad check](../check_pair_pads.py) refilled each output and compared sets of connected pad UUIDs by net. The audit also compared per-net copper inventories, locked copper, via centers inside effective SMD pad polygons, KiCad DRC summaries, selected portfolio arms and phase 6 diagnostics excluding timings. All ten final configurations and all twelve timing runs matched their references on these checks. The five Raiden, RP Micro and Glasgow QFN configurations used fresh parent runs. The other controls used the saved Wave 8.30 QFN and Wave 8.29 default outputs.

| Board | Mode | Opens | DRC errors | Vias | Wire (mm) | Clean |
| --- | --- | ---: | ---: | ---: | ---: | :---: |
| Raiden | Default | 7 | 0 | 221 | 963.591 | No |
| Raiden | QFN | 6 | 0 | 225 | 988.258 | No |
| Raiden | QFN + contacted | 4 | 0 | 226 | 1025.699 | No |
| RP Micro | Default | 18 | 7 | 74 | 490.409 | No |
| RP Micro | QFN | 18 | 7 | 74 | 490.409 | No |
| RP Micro | QFN + contacted | 17 | 7 | 75 | 495.121 | No |
| Glasgow | QFN | 56 | 4 | 627 | 3285.623 | No |
| Tier 1 | Default | 0 | 0 | 27 | 368.147 | Yes |
| Tier 1 | QFN | 0 | 0 | 27 | 368.147 | Yes |
| Bunny | QFN | 0 | 0 | 487 | 3010.009 | Yes |

Raiden retained GPIO35 under the standard guard and GPIO13, GPIO35 and GPIO5 with the contacted guard. RP Micro retained A0 with the contacted guard. All runs had zero hole warnings, overlapping drills, starved thermals, strict-plane foreign segments and constraint violations. No differential pairs, length groups or impedance solutions were requested. Tier 1 and Bunny remain the only clean boards. A clean pass does not certify via-in-pad manufacturability.

An earlier scratch-only experiment under build load reached the existing PathFinder time limit on Bunny after 13 iterations instead of 14. It passed cleanly with 481 vias. The final build completed 14 iterations and matched the reference with 487 vias. This illustrates the sensitivity of wall-clock cutoffs to machine load.

Formatting, workspace Clippy with warnings denied, 461 Rust tests, 63 script tests and 72 benchmark tests passed. The release build succeeded with the existing Cargo future-compatibility warning for `block 0.1.6`.
