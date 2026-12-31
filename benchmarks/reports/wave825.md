# Wave 8.25 — O(1) DRC Bounds, Spatial Dynamic Stamping, Pass-2 Probe Memoization, and 13-Board Baseline

## Changes implemented

- `crates/drc-check/src/lib.rs` and `crates/drc-check/src/edit/mod.rs` (157 LOC):
  - Added precomputed `max_rule_clr_nm`, `max_via_drill_r_nm`, and `max_via_drill_excess_nm` with `track_via_dims` invoked in `add_via`, `restore_via`, and `clear_routes` (re-scanning `0..fixed_via_count`), plus O(1) getters `max_clearance_nm()`, `max_via_drill_r_nm()`, and `max_via_drill_excess_nm()`.
  - Clamped `hw = (seg.width_nm / 2).max(0)` and `r = (via.diameter_nm / 2).max(0)` consistently across `clear_routes`, `add_segment`, `remove_segment`, `add_via`, `remove_via`, `restore_seg`, and `restore_via`, and used `(diameter_nm / 2).max(0)` in `track_via_dims` (note `crates/drc-check/src/lib.rs` is pre-existing and >500 LOC).
- `crates/router-cpu/src/plane/{raster_static.rs,raster.rs,islands.rs}` (183 / 191 / 216 LOC):
  - Replaced `max_via_drill_excess(drc)` full scans with O(1) `drc.max_via_drill_excess_nm()`.
- `crates/router-cpu/src/pipeline/dyn_stamp.rs` (437 LOC), `crates/router-cpu/src/pipeline/ripup.rs` (361 LOC), and `crates/grid-core/src/grid.rs`:
  - Extracted `StampCtx` and shared `stamp_committed_in_window` with saturating clearance/radius math and conservative `seg_pad` / `via_pad` (covering the `rv_hole = dr.max(o_dr) + vr.max(o_vr) + hclr` cross term via `via_extra = task_r.max(max_via_drill_r_nm) + max_via_drill_excess_nm`).
  - Delegated `ripup::stamp_committed_into_dyn` directly to `stamp_committed_in_window`, eliminating duplicated stamping code.
  - Added `worth_spatial` area threshold (`q_w * q_h * 2 < board_w * board_h`) to avoid spatial-bucket sorting overhead on full-board scans, plus `#[cfg(test)] stamp_committed_in_window_spatial`.
  - Hardened `span_cells` in `crates/grid-core/src/grid.rs:117-120` with saturating subtraction and addition.
- `crates/router-cpu/src/pipeline/repair/{evict_memo.rs,pass2.rs}` (382 / 466 LOC):
  - Expanded `copper_areas` by segment half-width and `max(via_r, drill_r)`.
  - Added `ProbeSig`, `EvictMemo::{cached_probe, record_probe}`, `forget_plans()` clearing, `MAX_TOUCHED` bounding, and `probe_region` (covering `task.bbox_nm`, all `tap_ports`, all `AccessPort` endpoints, `effective_slack`, and `pad_margin`).
  - Wired `Pass2::try_ripup` probe caching under `fair_pass2` while keeping all `p6_stats` counters intact.
- Regression tests:
  - `crates/router-cpu/src/pipeline/dyn_stamp/tests_spatial.rs` (new, 280 LOC): independent full-scan parity across odd widths, oversized/large drills, `net_hole_clearances`, 3 mm `class_pair_clearances`, all 4 `exact_stamps × strict_boundary` modes, shifted nonzero-origin ROI extreme clearance (`i64::MAX / 2`) with live segment/via, and negative via diameter (`-400_000`) straddling a 2 mm bucket boundary across `add_via`, `DrcTxn` remove+rollback (`restore_via`), and `remove_via`.
  - `crates/router-cpu/src/pipeline/repair/evict_memo.rs`: `cached_probe_respects_sig_local_touch_forget_and_cap` and `copper_areas_expands_by_trace_width_and_via_radius`.

## Review & quality gate

- **Astra low review:** [Astra low review: Wave 8.25](t3-thread://v2/c492d585-cf0e-426d-b888-e45cbd33a011/thread:delegated-task:command%3Amcp%3A2f296705-30ba-488c-a954-10bb94f44071%3Adelegate-task%3Af4112f9c-9ffa-408d-921b-e3be21a51b6e) — **0 P0, 0 P1, 2 P2** (both resolved before commit: saturating `span_cells` in `grid.rs` with shifted-origin populated extreme-clearance test, and non-negative clamped radii/half-widths across `drc-check/src/lib.rs` and `edit/mod.rs` with negative-diameter via add/rollback/remove parity test).
- **Post-P2 quality gate:** `cargo fmt --all -- --check`, `cargo clippy --workspace --all-targets -- -D warnings`, **413** Rust tests (`19+15+1+57+5+15+294+7`, including `flags_off_parity`, `default_phase6_parity`, `tests_spatial`, and `evict_memo`), **62** script tests, **72** benchmark tests, release build, zero new `clippy::too_many_arguments` suppressions, and all touched new/refactored `.rs` files `< 500` LOC.

## Serial 10-run core comparison (`benchmarks/runs/w825/` vs `w824/`)

Single-pass release runs with `--router-bin target/release/kicad-router --allow-drc-fail` and exact KiCad `GetEffectivePolygon(lyr)` VIP audit (TankSync holdouts excluded). Note: single-pass runs do not establish formal speedup claims. **10/10** core runs kept **bit-exact** `vip`, `unconn`, `th`, `geom`, `ovlp=0`, `vias`, `wl`, and KiCad DRC `by_type` parity vs `w824`.

| Run | VIP | Unconn | Th | Geom | Ovlp | Vias | Wire mm | `w824` ms | `w825` ms | `Δ%` | `repair_ms` (`24→25`) | `pass2_ms` (`24→25`, `Δ%`) | `drc_eq` | CP |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---|---:|---:|
| `bunny_base` | `1→1` | `0/0` | `0/0` | `0/0` | `0` | `487→487` | `3010.01→3010.01` | `23589.5` | `23755.2` | `+0.7%` | `1437→1463` | `0→0` | True | True |
| `bunny_strict` | `0→0` | `0/0` | `0/0` | `0/0` | `0` | `487→487` | `3010.46→3010.46` | `23701.5` | `23874.6` | `+0.7%` | `1778→1819` | `0→0` | True | True |
| `face_base` | `0→0` | `0/0` | `0/0` | `0/0` | `0` | `160→160` | `453.73→453.73` | `544.7` | `556.8` | `+2.2%` | `189→192` | `39→39` | True | True |
| `fixed_base` | `1→1` | `6/6` | `5/5` | `0/0` | `0` | `447→447` | `2131.77→2131.77` | `25050.0` | `23718.0` | **`-5.3%`** | `13798→12515` | `7051→5796` (`-17.8%`) | True | False |
| `port_base` | `0→0` | `3/3` | `4/4` | `0/0` | `0` | `459→459` | `2311.21→2311.21` | `20547.1` | `18894.8` | **`-8.0%`** | `11320→10358` | `4549→3493` (`-23.2%`) | True | False |
| `ddr5_base` | `1→1` | `12/12` | `0/0` | `0/0` | `0` | `280→280` | `899.52→899.52` | `14002.5` | `12677.3` | **`-9.5%`** | `7432→5328` | `4892→2830` (`-42.2%`) | True | False |
| `bp5_base` | `3→3` | `21/21` | `0/0` | `10/10` | `0` | `713→713` | `3208.65→3208.65` | `33039.5` | `31045.1` | **`-6.0%`** | `23983→21959` | `13355→11506` (`-13.8%`) | True | False |
| `olimex_base` | `1→1` | `28/28` | `14/14` | `8/8` | `0` | `382→382` | `2576.14→2576.14` | `27556.0` | `24583.0` | **`-10.8%`** | `17372→14385` | `9265→6437` (`-30.5%`) | True | False |
| `cynthion_base` | `13→13` | `45/45` | `3/3` | `11/11` | `0` | `945→945` | `3367.86→3367.86` | `53312.4` | `46082.1` | **`-13.6%`** | `41694→34642` | `24542→17487` (`-28.7%`) | True | False |
| `cynthion_strict` | `13→13` | `45/45` | `3/3` | `11/11` | `0` | `945→945` | `3367.86→3367.86` | `57150.2` | `49713.8` | **`-13.0%`** | `44103→37542` | `24427→17388` (`-28.8%`) | True | False |

**Post-P2 parity sanity run (`benchmarks/runs/w825/ddr5_post_p2.json`):** bit-exact match vs `w825/ddr5_base.json` (`drc_eq: True`, `unconn=12`, `segs=1211`, `vias=280`, `wl=899.523mm`, `drc=0`, `ovlp=0`, `route_wall_ms=12165.9ms`).

## Expanded 5 new non-holdout multi-tier boards (9 runs)

| Run | VIP | Unconn | Th | Geom | Ovlp | Vias | `elim2l` | Wire mm | Route ms | CP | `by_type` |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `tier1_base` | `0` | `0` | `0` | `0` | `0` | `27` | `0` | `368.147` | `555.8` | **True** | `{}` |
| `tier1_swap2l` | `0` | `0` | `0` | `0` | `0` | `27` | `0` | `368.147` | `1206.8` | **True** | `{}` |
| `tier1_strict` | `0` | `0` | `0` | `0` | `0` | `27` | `0` | `368.147` | `535.7` | **True** | `{}` |
| `rp_micro_base` | `4` | `20` | `1` | `23` | `0` | `59` | `6` | `428.937` | `1892.0` | False | `{'clearance': 16, 'courtyards_overlap': 6, 'footprint_type_mismatch': 1, 'starved_thermal': 1}` |
| `rp_micro_swap2l` | `4` | `20` | `1` | `23` | `0` | `59` | `6` | `428.937` | `3525.8` | False | `{'clearance': 16, 'courtyards_overlap': 6, 'footprint_type_mismatch': 1, 'starved_thermal': 1}` |
| `raiden_base` | `0` | `25` | `0` | `0` | `0` | `137` | `0` | `622.021` | `2739.2` | False | `{}` |
| `raiden_strict` | `0` | `25` | `0` | `0` | `0` | `137` | `0` | `622.021` | `3285.7` | False | `{}` |
| `openjbod_base` | `0` | `2` | `0` | `11` | `0` | `280` | `0` | `2077.437` | `5737.2` | False | `{'annular_width': 2, 'hole_clearance': 9}` |
| `glasgow_base` | `3` | `49` | `0` | `4` | `0` | `661` | `0` | `3472.747` | `27805.6` | False | `{'footprint_type_mismatch': 4}` |

## Key diagnostics for Wave 8.26

- **`raiden_6e44df155e` (4L):** `0` DRC errors, `0` thermals, `0` overlaps, `0` VIP, **25 opens** in `2.7s` — fast, clean diagnostic board for Pass-2 / window-opt open closing.
- **`openjbod_4d657ca34d` (4L):** only **2 opens** (down from 5 in original human layout!), `0` VIP, `0` overlaps, plus **1 skipped SES item** and `11` inherited-class errors (`annular_width: 2, hole_clearance: 9`).
- **`glasgow_revC3` (4L):** **49 opens**, `3` VIP, `4` `footprint_type_mismatch`, plus **6 skipped SES items**.
- **`tier1_2layer` (2L):** `CP=True` (`0` DRC, `0` VIP, `0` overlaps), but `swap2l=0` leaves **27 vias** vs Freerouting's **12** (fails the 10% S+ via budget).
- **`rp_micro_a7baf36025` (2L):** `20` opens, `4` VIP, `1` starved thermal, and **16 `clearance` errors** (`courtyards_overlap: 6, footprint_type_mismatch: 1`).
- **S+ remains open.** Next (**Wave 8.26**): diagnose and fix skipped SES items (`openjbod`, `glasgow`), `rp_micro` `16` clearance errors, and `raiden` `25` opens / `tier1_2layer` 2L via excess (`27` vs `12`).
