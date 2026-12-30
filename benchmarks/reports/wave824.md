# Wave 8.24 — Indexed Plane Rasters, Contacted-Copper Guard, and Window-Opt VIP Ceiling

## Changes implemented

Targeted the two Wave 8.23 regressions (`cynthion` `13 -> 14` VIP & `+19.99s` overhead, and `bp5` `C501.2` introduced by `window_opt`):
- `crates/drc-check/src/lib.rs`: hardened `LayeredGrid::range` with `saturating_sub` and added `DrcEngine::query_segs_in_bbox` / `query_vias_in_bbox` (layer and inverted-bbox guards).
- `crates/router-cpu/src/plane/raster_static.rs` (new, 193 LOC), `mod.rs`, `raster.rs` (191 LOC), `thermal.rs` (250 LOC), `islands.rs` (216 LOC), `guard/mod.rs` (164 LOC):
  - Shared `GridSpec::{point, cut_in}` (zero duplication, zero new `clippy::too_many_arguments` suppressions).
  - `StaticRaster` caches static copper masks and `max_plane_clearance(board, p)` inside `PlaneGuard`'s `RefCell<RasterCache>` via `Islands::build_cached`.
  - `Raster::from_static` subtracts only spatially indexed dynamic segments/vias (accounting for `max_via_drill_excess` and `min_hole_clearance_nm`) before running the 4-pass morphological opening filter.
  - `ThermalSite::new_indexed` replaces linear `d.segs`/`d.vias` scans in `clear()` with `query_segs_in_bbox` / `query_vias_in_bbox` (keeping `ThermalSite::new` for `reserve.rs` and tests).
  - Replaced unchecked clearance-plus-radius arithmetic with `.saturating_add(...)` in `raster.rs` and `thermal.rs`.
- `crates/router-cpu/src/post/relocate_strict/{mod.rs,search.rs,tests*.rs}` and `crates/router-cpu/src/pipeline/verify/polish.rs`:
  - Switched `relocate_smd_via_in_pads_strict` to `GuardMode::ContactedCopper` (preserving starvation, `NetPartition`, contacted-group, and slot-ID cluster checks while stopping uncontacted-fragment false rejections on `IC1.G9`/`C13.1`); dropped unused `StrictRelocateCtx.cfg` and `StrictFixture::run`'s `mode` argument.
  - Tightened `try_fine_roi` (`Pad` `pad_m = 2_000_000`, `PlaneDrop` `pad_m = 1_500_000`, `max_cells = 180_000`).
- `crates/router-cpu/src/window_opt/{mod.rs,oracle.rs,foreign.rs,metal_dispatch.rs,crossing.rs,net_evict/mod.rs,tests.rs,tests_w5.rs}` and `crates/router-cpu/src/pipeline/metrics.rs`:
  - Added `forbid_new_smd_vip: bool` (default `false`, wired to `!cfg.allow_via_in_pad && cfg.phase6.strict_smd_relocate`) and `OracleScore::accepts(&self, best, forbid_new_smd_vip)` across all 5 `window_opt` accept paths (`WindowOracle::accept`, `tentative_accept`, `foreign.rs:468`, `crossing.rs:298`, `net_evict/mod.rs:43`).
- Regression tests:
  - `crates/router-cpu/src/plane/tests/raster_tests.rs` (439 LOC): `static_raster_cache_and_spatial_queries_match_full_build` plus independent full-scan parity test `full_scan_parity_odd_widths_oversized_drills_and_extreme_bounds` (odd widths, oversized drill, high `min_hole_clearance_nm`, 3 mm class-pair clearance, `i64::MAX / 2` clearance, and `i64::MAX` bbox).
  - `crates/router-cpu/src/window_opt/tests.rs` (460 LOC): `oracle_accepts_enforces_forbid_new_smd_vip` and `window_oracle_accept_rejects_new_smd_vip_when_enabled`.

## Review & quality gate

- **Astra low review:** [Astra low review: Wave 8.24](t3-thread://v2/c492d585-cf0e-426d-b888-e45cbd33a011/thread:delegated-task:command%3Amcp%3A2f296705-30ba-488c-a954-10bb94f44071%3Adelegate-task%3A1b855044-a08e-4d2e-a665-3caa6e18b30b) — **0 P0, 0 P1, 2 P2** (both resolved before benchmarking: independent full-scan reference test in `raster_tests.rs` and `.saturating_add(...)` clearance/radius arithmetic in `raster.rs` and `thermal.rs`).
- **Quality gate (post-fix):** `cargo fmt --all -- --check`, `cargo clippy --workspace --all-targets -- -D warnings`, **409** Rust tests (`19+15+1+57+5+15+290+7`), **62** script tests, **72** benchmark tests, release build, and all touched `.rs` files `< 500` LOC (default-off parity tests `flags_off_parity` and `default_phase6_parity` passed).

## Serial 16-run A/B evaluation (`benchmarks/runs/w824/`)

Single-pass release runs with `--router-bin target/release/kicad-router --allow-drc-fail` (holdout `tanksync_rx_11ca70b935` excluded). Small-SMD VIP counts measured with KiCad's exact `p.GetEffectivePolygon(lyr)` distance check (`dist <= min(vd/2, 50 µm)`). All **8/8** pairs achieved exact KiCad DRC `by_type`, `unconnected_count`, `starved_thermal_count`, `geometric_drc_errors`, and `overlapping_drills == 0` parity.

| Run | VIP (`base → strict`) | Reloc | Unconn | Thermal | Geom | Ovlp | Vias | Stitch | Wire mm (`base → strict`) | Route ms (`base → strict`) | `Δms` | `w823_v3 Δms` | CP |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|---|---:|---:|---:|
| `bunny_mainboard` | **`1 → 0`** | `1 → 2` | `0/0` | `0/0` | `0/0` | `0/0` | `487 → 487` | `105 → 105` | `3010.010 → 3010.460` | `23589.5 → 23701.5` | **`+111.9`** | `+956.0` | True |
| `crabby_face` | `0 → 0` | `1 → 1` | `0/0` | `0/0` | `0/0` | `0/0` | `160 → 160` | `7 → 7` | `453.729 → 453.729` | `544.7 → 662.0` | **`+117.3`** | `+208.6` | True |
| `crabby_1s (fixed)` | **`1 → 0`** | `2 → 3` | `6/6` | `5/5` | `0/0` | `0/0` | `447 → 447` | `22 → 22` | `2131.773 → 2131.759` | `25050.0 → 26148.0` | **`+1098.0`** | `+1691.8` | False |
| `crabby_1s (port)` | `0 → 0` | `2 → 2` | `3/3` | `4/4` | `0/0` | `0/0` | `459 → 459` | `15 → 15` | `2311.211 → 2311.211` | `20547.1 → 22329.5` | `+1782.4` | `+1787.6` | False |
| `antmicro_ddr5_testbed` | **`1 → 0`** | `0 → 1` | `12/12` | `0/0` | `0/0` | `0/0` | `280 → 280` | `0 → 0` | `899.523 → 899.598` | `14002.5 → 15437.9` | **`+1435.4`** | `+1602.7` | False |
| `buspirate5_rev10a` | **`3 → 2`** | `1 → 2` | `21/21` | `0/0` | `10/10` | `0/0` | `713 → 713` | `54 → 53` | `3208.648 → 3211.564` | `33039.5 → 34867.0` | **`+1827.5`** | `+1885.3` | False |
| `olimex_esp32_poe_m2` | `1 → 1` | `0 → 0` | `28/28` | `14/14` | `8/8` | `0/0` | `382 → 382` | `4 → 4` | `2576.135 → 2576.135` | `27556.0 → 29065.7` | `+1509.7` | `+1479.7` | False |
| `cynthion` | **`13 → 13`** | `9 → 9` | `45/45` | `3/3` | `11/11` | `0/0` | `945 → 945` | `110 → 110` | `3367.863 → 3367.863` | `53312.4 → 57150.2` | **`+3837.8`** | `+19988.3` | False |

## Findings and decision

- **`cynthion` regression resolved:** `('+1V1', 131599, 93332)` on `IC1.G9`/`C13.1` is eliminated (`VIP 13 → 13`, `removed=[] added=[]`, `vias 945 → 945`), and overhead dropped **5.2×** (`+19988.3 ms → +3837.8 ms`).
- **`buspirate5_rev10a` leak resolved:** `C501.2` is no longer introduced (`added=[]`); `RN315.8` is removed (`3 → 2`), leaving `U503.10` (`0.0 µm`) and `RN307.4` (`21.1 µm`); wirelength grew only `+2.92 mm` vs `+10.29 mm` in `w823_v3`.
- **Zero regressions across all 8 pairs:** `bunny_mainboard` (`+111.9 ms`, **8.5×** lower overhead than `w823_v3`), `crabby_face` (`+117.3 ms`), `crabby_1s (fixed)`, `crabby_1s (port)`, and `antmicro_ddr5_testbed` all held exact `VIP = 0` with `drc_eq = True` and `ovlp = 0`.
- **Decision:** Keep `--p6-strict-smd-relocate` **opt-in (default OFF)** until multi-rep S+ gates pass (note single-pass runs do not establish formal speedup). Next (**Wave 8.25**): address remaining corpus S+ blockers (opens on `crabby_1s`, `ddr5`, `olimex`, `bp5`, `cynthion`; thermals on `crabby_1s`, `olimex`, `cynthion`; and boxed-in VIPs `RM2.4.1`, `U503.10`/`RN307.4`, and the 13 `cynthion` sites via preventative escape/phase-B/C SMD via avoidance or local 1-blocker eviction). **S+ remains open.**
