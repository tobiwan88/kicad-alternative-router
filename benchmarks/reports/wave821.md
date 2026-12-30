# Wave 8.21 — Pad-Edge Voronoi, Adaptive ROI Ladder, Reused Main Scratch, and 6-Pad Blocker Reconnect

## Code changes and LOC

Kept `--p6-escape-repair` opt-in (`default = false`) with zero behavioral changes to default routing paths. Wave 8.21 simplifies Voronoi avoid-zone modeling to exact pad-edge distance, extends blocker reconnect capacity to 6-pad blockers, adds an adaptive ROI pitch ladder (`75k -> 50k` when `75k` fits; `75k -> 100k -> 125k` only on `grid_limit`), makes `search_main_grid` reuse one `AStarScratch` across fallback calls with fast-first escalation (`try_main_escalate`, escalating to `fast=false` only on `prefix == "r"` when `mv >= CAP_VISITED`), and preserves `+main:<reason>` diagnostics.

| File | LOC | Summary |
|---|---:|---|
| `crates/router-cpu/src/pipeline/retry/escape_diag.rs` | 119 | `avoid_zones_for_pads(pad_ids: &[usize])` using `radius_nm: 450_000` |
| `crates/router-cpu/src/pipeline/retry/escape_repair.rs` | 199 | Holds one `Option<AStarScratch>` (`main_sc`) per `run_escape_repair` call |
| `crates/router-cpu/src/pipeline/retry/escape_step.rs` | 190 | Adaptive pitch ladder (`75k -> 50k` or `75k -> 100k -> 125k` on `grid_limit`), fast-first `try_main_escalate`, `+main:<m_err>` |
| `crates/router-cpu/src/pipeline/retry/escape_tx.rs` | 175 | Raised `MAX_RECONNECT_STEPS` `4 -> 6` (matching `MAX_BLOCKER_PADS = 6`), moved `commit_step` here, threaded `main_sc` |
| `crates/router-cpu/src/pipeline/retry/mask.rs` | 198 | `AvoidZone { pad_id, radius_nm }`, exact pad-edge Voronoi (`dz = pad_to_point_dist`, `d_own <= 50_000.0 \|\| d_own <= dz`), `PadShape::Obb` elongated-pad test |
| `crates/router-cpu/src/pipeline/retry/route.rs` | 330 | Reused `AStarScratch` in `search_main_grid` (dimension check, clears `steiner_*`/`dead_access`), `prev_gen` early-exit `visited = 0` fix |
| `crates/router-cpu/src/pipeline/retry/mod.rs` | 201 | Registers `#[cfg(test)] mod escape_repair_v3_tests;` |
| `crates/router-cpu/src/pipeline/retry/escape_repair_v2_tests.rs` | 383 | Updated `route_pair_step` calls to pass `&mut None` |
| `crates/router-cpu/src/pipeline/retry/escape_repair_v3_tests.rs` | 197 | 4 regression tests: 400 µm elongated `PadShape::Obb` Voronoi, 6-pad blocker reconnect, deterministic `main_sc` reuse, and early-exit `visited == 0` |

## Review and verification gate

- **Astra low review:** [Astra low review: Wave 8.21](t3-thread://v2/c492d585-cf0e-426d-b888-e45cbd33a011/thread:delegated-task:command%3Amcp%3A2f296705-30ba-488c-a954-10bb94f44071%3Adelegate-task%3Ad8adc69c-d555-4fbd-9d65-c5e0cec7d996) (`gpt-6.3-astra`, `low`, read-only) — **Changes requested (0 P0, 0 P1, 2 P2)**. Both P2 findings resolved before commit:
  1. **Stale `visited` count on early A* exit (`route.rs`):** Captured `prev_gen = scratch.gen` before `route_attempt(...)`; when `scratch.gen == prev_gen`, `search_main_grid` now reports `visited = 0` so prior scratch state cannot falsely trigger full-search escalation. Added `search_main_grid_reports_zero_visits_when_astar_exits_early` in `escape_repair_v3_tests.rs`.
  2. **Elongated-pad fixtures used `PadShape::Circle` (`mask.rs`, `escape_repair_v3_tests.rs`):** Switched both fixtures to `PadShape::Obb` (`corner_r_nm = 0, angle_deg = 0.0`) and asserted `(4_400_000, 4_800_000)` (`360 µm <= 450 µm` from pad 1's `hy = 440 µm` OBB tip, vs `700 µm > 450 µm` if circular) is blocked on `F.Cu` and via column while pad 0's own tip `(4_000_000, 4_800_000)` remains unblocked.

```sh
cargo fmt --all -- --check                              # pass
cargo clippy --workspace --all-targets -- -D warnings   # pass
cargo test --workspace                                  # 393 passed, 0 failed (274 in router-cpu)
python3 -m unittest discover -s scripts                 # 62 passed
python3 -m unittest discover -s benchmarks              # 72 passed
cargo build --release -p router-cli                     # pass
```

## Serial multi-board evaluation (`benchmarks/runs/w821/`)

Single-pass release runs using `--router-bin target/release/kicad-router --allow-drc-fail` and KiCad refill/DRC (no formal speedup claim).

| Run | Baseline | Arm | Unconn | Thermal | Geom | Ovlp | Vias | Wire mm | Base ms | `w820_v3` ms (Δ) | `w821` ms (Δ vs Base / Δ overhead) | CP | `escape_repairs` connected |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---|---|---:|---|
| `crabby_1s` `port_er` | `w818/port_w817` | `split_plane_8` | `3→3` | `4→4` | `0→0` | 0 | `459→459` | `2311.211→2311.211` | `20645.7` | `25525.5` (`+4879.9`) | `23077.1` (`+2431.5`, **`-50.2%`**) | False | `0/2` |
| `crabby_1s` `fixed_er` | `w818/fixed_base` | `split_plane_6` | `6→6` | `5→5` | `0→0` | 0 | `447→447` | `2131.773→2131.773` | `24764.3` | `34446.5` (`+9682.3`) | `30952.0` (`+6187.7`, **`-36.1%`**) | False | `0/5` |
| `antmicro_ddr5_testbed` `ddr5_er` | `w818/ddr5_base` | `split_m1_fast` | **`12→10`** | `0→0` | `0→0` | 0 | `280→285` | `899.523→934.594` | `14155.4` | `27802.9` (`+13647.5`) | `25587.3` (`+11431.9`, **`-16.2%`**) | False | `2/9` (`DQ1`, `DQ3` `swap_order`) |
| `antmicro_ddr5_testbed` `ddr5_wo_er` | `w820_v3/ddr5_sp6_base` | `split_plane_6` | **`11→7`** | `0→0` | `0→0` | 0 | `282→286` | `912.340→988.671` | `12814.4` | `32685.1` (`+19870.7`) | `30130.8` (`+17316.4`, **`-12.9%`**) | False | `4/8` (`CS_N` direct, `DQ3`/`OTD_CA_A`/`TDQS_N` `swap_order`) |
| `olimex_esp32_poe_m2` `olimex_er` | `w818/olimex_base` | `split_plane_8` | `28→28` | `14→14` | `8→8` | 0 | `382→382` | `2576.135→2576.135` | `26424.8` | `47056.1` (`+20631.2`) | `41629.3` (`+15204.5`, **`-26.3%`**) | False | `0/13` |
| `buspirate5_rev10a` `bp5_er` | `w819/bp5_base` | `m1_low_via` | `21→21` | `0→0` | `10→10` | 0 | `713→713` | `3208.648→3208.648` | `33315.7` | `55096.5` (`+21780.8`) | `50385.0` (`+17069.4`, **`-21.6%`**) | False | `0/16` |
| `crabby_face` `face_er` | `w818/face_base` | `split_m1_fast` | `0→0` | `0→0` | `0→0` | 0 | `160→160` | `453.729→453.729` | `540.4` | `552.5` (`+12.1`) | `545.5` (`+5.1`, **`-58.2%`**) | True | `0/0` |

### Stage totals and KiCad audits (`copper_inventory.py`)

- Stage counts across the 7 runs:
  - `w820_v3`: `t_grid=3, r_grid=1, r_search=46, t_search=139`
  - `w821`: **`t_grid=0, r_grid=0, r_search=39, t_search=149`**
- `w821` vs `w820_v3` copper audits (`copper_inventory.py`): **bit-exact parity (`changes=0, protected_changes=[], missing_reference_copper=[]`) on ALL 7 boards**, so `w820_v3`'s KiCad audits (`locks={}`, `vip added=[]`, `th+=0`, `lost=[]`) hold identically.
- `PlaneGuard` caught and rolled back 7 real plane/thermal regressions (including `/R_P`: `plane:thermal /GND R45.2 zone=20=1` on `fixed_er`, `/RR_C` on `fixed_er`, `/GPIO23\MDC(RMII)` on `olimex_er`, `BUFDIR0` and `Net-(U501-QA)` on `bp5_er`).
- **Post-P2 parity check (`benchmarks/runs/w821_final/ddr5_er`):** bit-exact match vs `w821/ddr5_er` (`changes={}`, `unconnected_count=10`, `starved_thermal_count=0`, `geometric_drc_errors=0`, `overlapping_drills=0`, `total_segs=1230`, `total_vias=285`, `total_wirelength_mm=934.594`, `DQ1`/`DQ3` connected, `route_wall_ms=26919.0`).

## Verdict

Wave 8.21 cuts `--p6-escape-repair` wall-clock overhead by **`12.9%` to `58.2%`** across all 7 runs while keeping bit-exact copper parity with Wave 8.20 (`ddr5_er`: `12 -> 10` opens, `ddr5_wo_er`: `11 -> 7` opens, `face_er`: `CP=True`, `0` regressions), eliminates `t_grid`/`r_grid` (`0/0`), extends reconnect capacity to 6-pad blockers, and resolves both Astra low P2 findings (`0 P0, 0 P1, 2 P2`). Keep `--p6-escape-repair` **opt-in** (`default = false`); **S+ remains open**. Next (**Wave 8.22**): local sub-branch / partial-window eviction for multi-pad blockers (e.g., `/CHG_OUT`, `+1V1`, `BPIO6`) instead of ripping up distant innocent pads, plus thermal/open follow-ups.
