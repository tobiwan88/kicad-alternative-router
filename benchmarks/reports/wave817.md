# Wave 8.17 — raster opening quantization

## Code changes and LOC

All Wave 8.17 touched/new `.rs` files are `<= 200` LOC:

| File | LOC | Summary |
|---|---:|---|
| `crates/router-cpu/src/plane/raster_grid.rs` | 46 | Jointly selects kernel count `k` and `pitch` in `choose_grid` so `k * pitch` stays tight above `min_thickness_nm` (`250 µm -> 4 × 62.5 µm = 250.000 µm` instead of `4 × 75 µm = 300 µm`), rejects nonpositive inputs, uses `O(log k_max)` binary search under `MAX_CELLS = 1_048_576`, and falls back to checked pitch doubling when `k == 1` |
| `crates/router-cpu/src/plane/raster.rs` | 200 | Calls `choose_grid` (re-exported for tests) and keeps the `point_in_polygon` short-circuit before `board.outline_nm` edge checks |
| `crates/router-cpu/src/plane/tests/raster_tests.rs` | 138 | 5 regression tests: monotonicity/exactness across 12 thresholds, kernel-step coarsening + `i64::MAX` / nonpositive inputs, `250 µm` narrow neck open/survive, 25/25 translated `J4.2 F.Cu` diagonal-corner checks, and `400 × 400 µm` small pour |
| `crates/router-cpu/src/plane/tests/thermal.rs` | 200 | Restored `wide_diagonal_spokes_survive_minor_polygon_corner_clip_when_core_fits` to the real `min_thickness_nm = 250_000` |
| `crates/router-cpu/src/plane/tests.rs` | 149 | Wired `mod raster_tests;` |

## Astra low review findings and fixes

Read-only review (`gpt-6.3-astra`, `low`) returned **0 P0**, **1 P1**, and **2 P2** findings — all resolved before committing:

1. **P1 — Unbounded `k -= 1` decrement (`plane/raster_grid.rs`):** replaced linear decrement with binary search over `1..=k_max` (`O(log k_max)`). Added regression check `choose_grid(i64::MAX, i64::MAX, i64::MAX)`.
2. **P2 — Nonpositive input validation (`plane/raster_grid.rs`):** returns `None` immediately when `w <= 0 || h <= 0 || thickness <= 0` before subtracting `1`. Added regression checks for `0`, `-1`, and `i64::MIN`.
3. **P2 — Eager `in_board` check (`plane/raster.rs`):** restored early `if !point_in_polygon(...) { continue; }` short-circuit before evaluating `board.outline_nm`.

Post-fix `crabby_face` spot parity check (`benchmarks/runs/w817/face_check.json`) matched identically: `CP=True`, `vias=160`, `wl=453.729 mm`, `stitch=7`, `risk=7`, `route=768.8 ms`.

## Serial multi-board verification (`benchmarks/runs/w817/`)

All runs used the release `kicad-router` binary. Single-pass diagnostic runs — no speed claims are made.

| Board / Run | Arm | Opens | Thermal | Geom | Ovlp | Vias (Δ vs w816_v2) | Wire mm | Stitch | Reconn | Risk | Route ms |
|---|---|---:|---:|---:|---:|---|---:|---:|---:|---:|---:|
| `crabby_1s` `port_base` | `split_plane_8` | 3 | 4 | 0 | 0 | 459 (`-4`) | 2311.211 | 15 | 0 | 38 | 23532.88 |
| `crabby_1s` `port_reconnect` | `split_plane_8` | 3 | 4 | 0 | 0 | 459 (`-4`) | 2311.211 | 15 | 0 | 38 | 23982.90 |
| `crabby_1s` `fixed_base` | `split_plane_6` | 6 | 5 | 0 | 0 | 447 (`-3`) | 2131.773 | 22 | 0 | 29 | 31075.42 |
| `crabby_1s` `fixed_reconnect` | `split_plane_6` | 6 | 5 | 0 | 0 | 447 (`-3`) | 2131.773 | 22 | 0 | 29 | 31388.41 |
| `crabby_face` `face_base` | `split_m1_fast` | 0 | 0 | 0 | 0 | 160 (`-4`) | 453.729 | 7 | 0 | 7 | 749.21 |
| `tanksync_rx_11ca70b935` `tanksync_rx` | `2l_high_repair` | 0 | 0 | 0 | 0 | 14 (`0`) | 1202.798 | 0 | 0 | 1 | 1634.27 |
| `olimex_esp32_poe_m2` `olimex_base` | `split_plane_8` | 28 | 14 | — | 0 | 382 (`0`) | 2576.135 | 4 | 0 | 129 | 26328.75 |
| `antmicro_ddr5_testbed` `ddr5_base` | `split_m1_fast` | 12 | 0 | 0 | 0 | 280 (`0`) | 899.523 | 0 | 0 | 0 | 14116.84 |

### KiCad audits (`w816_v2` → `w817`)

All 6 audited pairs had `lost=[]`, `gained=[]`, `locks={}`, `th+={}`, `th-={}`, and bit-identical planar wirelength:

- `w816_v2/port_base -> w817/port_base`: `/GND` vias `158 -> 154` (plus 1 relocated stitch via each on `/5V_SERVO` and `/VBAT_SW`, net `0`).
- `w816_v2/fixed_base -> w817/fixed_base`: `/GND` vias `162 -> 160`, `/CELL_NEG` vias `5 -> 4` (plus relocated stitch vias on `/5V_SERVO` and `/VBAT_SW`).
- `w816_v2/face_base -> w817/face_base`: `/GND` vias `81 -> 77` (`CP=True`).
- `w816_v2/olimex_base -> w817/olimex_base`: 4 relocated `GND` stitch vias (`86 -> 86`).
- `w817/port_base -> w817/port_reconnect` & `w817/fixed_base -> w817/fixed_reconnect`: identical (`reconn=0`, `net_diffs={}`).

### Thermal-trace accuracy (`benchmarks/thermal_trace.py`)

- `w817/port_base`: `obs=249, pred=38, kicad=4, uniq=4, caught=4` (risk `45 -> 38`). **`J4.2 F.Cu`** moved from `(3,False)->(1,False)` to **`(4,False)->(2,True)`** (exact 2-spoke isolated match with KiCad); `J4.2 In2.Cu` stayed `(4,False)->(2,True)`.
- `w817/fixed_base`: `obs=249, pred=29, kicad=5, uniq=5, caught=5` (risk `32 -> 29`). **`J4.2 F.Cu`** moved from `(3,False)->(3,True)` to **`(4,False)->(4,True)`** (all 4 static spokes preserved).
- `w817/olimex_base`: `obs=100, pred=69, kicad=14, uniq=14, caught=9` (risk `131 -> 129`; 5 misses remain `static=2..3, routed=2`).

## Verdict

Wave 8.17 eliminates the discontinuous opening-thickness jump, detects all 4 static spokes on `J4.2 F.Cu` across 25/25 translation offsets, matches KiCad's 2-spoke isolated finding on `port_base`, and saves 3–4 unnecessary stitching vias on `crabby_1s` and `crabby_face` with zero regressions. Next: **Wave 8.18** (shared candidate-safety validator for `layer_swap_2l` and `plane/stitch.rs` — Astra P1 #4 & #5).
