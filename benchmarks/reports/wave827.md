# Wave 8.27 — Side-Independent QFN/QFP/LGA Perimeter Array Detection

## Root cause

1. **`lattice.rs::fit_perimeter` corner-column phase coupling:** The prior perimeter fitter projected top/bottom rows onto the global phase `xmin + ix * px` anchored to the left pad column. Real IPC-7351 QFNs have asymmetric corner gaps (`raiden` `U1`: 0.85 mm at 0.40 mm pitch; `rp_micro` `U1`: 0.838 mm; `glasgow` `U1`: 0.75 mm at 0.50 mm pitch; `cynthion` `U1/U2/U6/U8/U9/U11/U12/U13/U14`: 0.69–0.76 mm; `olimex` `U4`), so `fit_perimeter` always failed and fell through to `fit_rows`, whose orientation-sensitive `modal_pads` discarded 2 of 4 sides. On `raiden_6e44df155e`, 21 of 25 opens were on the 2 dropped sides of `U1`.
2. **Un-gated 4-sided via-dogbone cages (`w827` ablation):** Enabling `ArrayKind::Perimeter` dogbones and `SiteShield` on grid-clear QFNs (where every pin already has an unblocked plain surface tap port) caused unnecessary via reservations and regressions in `w827` (`fixed_base`: `6/5 → 8/6`, `port_base`: `3/4 → 2/6`, `olimex_base`: `28/22 → 29/26`, `cynthion_base`: `th 3 → 5`, `45.7s → 70.2s`).

## Changes implemented

- **`crates/grid-core/src/package/perimeter.rs` (new, 421 LOC):**
  - Independent 1D `fit_side` for each outer edge (`top`, `bot`, `left`, `right`) with 2D residual filtering, `>= 90%` raw inliers, `>= 70%` side-span occupancy, and `span <= 512`.
  - `fit_minor_pair`: recovers 2-pad minor sides strictly inside perpendicular bounds at `ref_pitch` spacing (handles asymmetric `4/4/2/2` QFN-12 packages).
  - `align_axis`: reconciles opposite-side pitch/phase (rejecting half-pitch staggered dual rows so they remain `ArrayKind::Rows`) and enforces `>= 70%` occupancy against the combined shared span on both opposite sides.
  - Boundary-only `(ix, iy)` indexing with `by_id` + `seen` corner deduplication.
  - Coverage validation: accepts `unmapped == 0`, OR `>= 75%` with `interior_thermal_only` (strictly interior pads differing in rotation-invariant size by `> 100 µm`), OR `>= 90%` with exactly one `single_centered_interior` exposed pad (rejects depopulated BGAs with `>= 2` same-size interior balls even above 90%).
- **`crates/grid-core/src/package/lattice.rs` (222 LOC) & `mod.rs` (127 LOC):**
  - Removed old `fit_perimeter` / `predy_from`, exposed shared constants/helpers as `pub(super)`, wired `perimeter::fit_perimeter`, and added `PadArray::populated_sides(&self) -> usize` (counts distinct boundary edges containing strictly non-corner cells).
- **`crates/router-cpu/src/escape/ports.rs` (425 LOC):**
  - Added `AugmentCtx::has_near_surface_tap` and gated 3+/4-sided `ArrayKind::Perimeter` via-dogbones in `augment_tap_ports` so they run only when at least one active pad (`wants_access(pad)`) lacks an unblocked plain surface tap port within `near = (pad.bound_r_nm + pitch_nm * 2).max(pitch_nm * 3)`. Leaves `Area`, `Rows`, and 2-sided `Perimeter` SOIC/TSSOP arrays unchanged.
- **Tests:**
  - `crates/grid-core/src/package/tests_perimeter.rs` (new, 385 LOC): phase-offset QFN-56 (0.4 mm and 0.5 mm), QFN-24 with multi-island thermal pads, asymmetric QFN-12 (`4/4/2/2`), 3-sided castellation, `populated_sides()` checks, and negative controls (depopulated BGA `< 90%` and `>= 90%` with 2 same-size interior balls, single-row USB-C, mismatched opposite-side pitch, displaced opposite rows).
  - `crates/router-cpu/src/escape/tests/arrays.rs` (464 LOC): `perimeter_gate_skips_clear_4sided_runs_stranded_4sided_and_keeps_2sided`.

## Reviews & quality gate

- [Astra low review: Wave 8.27](t3-thread://v2/c492d585-cf0e-426d-b888-e45cbd33a011/thread:delegated-task:command%3Amcp%3Aa52e7a24-d20e-4b93-b62c-1334c83fd58b%3Adelegate-task%3A91a481d3-ecbb-4664-a588-5586d6146594) — 0 P0, 0 P1, 2 P2 (both resolved in v2: shared-span 70% occupancy in `align_axis`, and `single_centered_interior` guard against `>= 2` same-size interior balls at `>= 90%` coverage).
- [Astra low re-review v2: Wave 8.27](t3-thread://v2/c492d585-cf0e-426d-b888-e45cbd33a011/thread:delegated-task:command%3Amcp%3Aa52e7a24-d20e-4b93-b62c-1334c83fd58b%3Adelegate-task%3Ab5d539b5-95d9-4d81-85a9-722847157309) — **0 P0, 0 P1, 0 P2**, 2 P3 notes queued for Wave 8.28 (deduplicate `primary_tap_reach_nm` between `ports.rs` and `tap_ports.rs`; distinguish clamped fallback ports in `build_pad_tap_ports`).
- **Quality gate (v2):** `cargo fmt --all -- --check`, `cargo clippy --workspace --all-targets -- -D warnings`, **442** Rust tests (`25+20+1+71+5+15+298+7`), **63** Python script tests, **72** Python benchmark tests, `cargo build --release -p router-cli` (`28.90s`), all touched `.rs` files `< 500` LOC (largest: `arrays.rs` 464, `ports.rs` 425, `perimeter.rs` 421, `tests_perimeter.rs` 385).

## Serial 10-board verification (`benchmarks/runs/w827_v2/` vs `w826_final`/`w825`)

Single-pass release runs with `--router-bin target/release/kicad-router --allow-drc-fail` (TankSync holdouts excluded; single-pass runs do not establish formal speedup claims). `VIP` is exact KiCad `GetEffectivePolygon(lyr)` center-inside-SMD-pad count (including large/thermal pads). Net opens across the 10 boards dropped **`188 → 168` (`-20`)**.

| Run | Base | `arr` | `acc` | `np` | Unconn | DRC | Geom | Th | Ovlp | `VIP` | Vias | Wire mm | Route ms | `cu_eq` | CP |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `raiden_base` | `w826_final` | `1→1` | `22→49` | **`273→0`** | **`25→7`** | `0→0` | `0→0` | `0→0` | `0` | `2→2` | `137→221` | `622.021→963.591` | `2669.5→2800.3` | False | False |
| `rp_micro_base` | `w826_final` | `1→1` | `25→52` | **`65→0`** | **`20→18`** | **`8→7`** | `7→7` | **`1→0`** | `0` | `2→2` | `66→74` | `486.687→490.409` | `1926.1→2530.0` | False | False |
| `tier1_base` | `w826_final` | `2→2` | `32→32` | `0→0` | `0→0` | `0→0` | `0→0` | `0→0` | `0` | `0→0` | `27→27` | `368.147→368.147` | `527.4→528.7` | **True** | **True** |
| `bunny_base` | `w826_final` | `2→2` | `24→24` | `0→0` | `0→0` | `0→0` | `0→0` | `0→0` | `0` | `9→9` | `487→487` | `3010.009→3010.009` | `23436.8→23757.3` | **True** | **True** |
| `ddr5_base` | `w826_final` | `4→4` | `202→202` | `0→0` | `12→12` | `0→0` | `0→0` | `0→0` | `0` | `0→0` | `280→280` | `899.523→899.523` | `12454.9→12771.1` | **True** | False |
| `fixed_base` | `w826_final` | `1→1` | `28→28` | `0→0` | `6→6` | `5→5` | `0→0` | `5→5` | `0` | `3→3` | `447→447` | `2131.773→2131.773` | `23842.1→25813.0` | **True** | False |
| `port_base` | `w826_final` | `1→1` | `28→28` | `0→0` | `3→3` | `4→4` | `0→0` | `4→4` | `0` | `4→4` | `459→459` | `2311.211→2311.211` | `18894.8→20885.8` | **True** | False |
| `olimex_base` | `w825` | `1→1` | `34→34` | `0→0` | `28→28` | `22→22` | `8→8` | `14→14` | `0` | `4→4` | `382→382` | `2576.135→2576.135` | `24583.0→25499.7` | **True** | False |
| `glasgow_base` | `w825` | `9→8` | `236→209` | `364→364` | `49→56` | `4→4` | `4→4` | `0→0` | `0` | `1→1` | `661→627` | `3472.746→3285.623` | `27805.6→34465.5` | False | False |
| `cynthion_base` | `w826_final` | `7→3` | `330→287` | `102→102` | **`45→38`** | `14→14` | `11→11` | `3→3` | `0` | **`15→13`** | **`945→926`** | `3367.863→3402.498` | **`45679.2→41177.1`** | False | False |

**Honest disclosure — `glasgow_base` (`49 → 56` opens):** Because `glasgow` `U1` (56-pin 0.50 mm QFN next to BGA-121 `U30`) is grid-clear on all pins at `149 µm`, the stranded-pin gate dropped the accidental partial 2-side `fit_rows` fanout that `w825` had (`arr 9 → 8`, `acc 236 → 209`, `av 87 → 73`). Note that the un-gated 4-sided `w827` run also scored `55` opens at `40.0s`, indicating `U1`/`U30` needs congestion-aware escape planning rather than unconditional `fit_rows` / `SiteShield` cages.

## Wave 8.28 follow-ups

- Address Astra low v2 P3 items: share `primary_tap_reach_nm` between `escape/ports.rs` and `tasks/tap_ports.rs`, and explicitly tag clamped fallback ports in `build_pad_tap_ports`.
- Root-cause skipped SES items (`openjbod`: 1, `glasgow`: 6).
- Close the 7 remaining open pins on `raiden_base` `U1` (2-segment axial surface escapes / congestion-aware fanout), `rp_micro_base` (`18` opens), and `glasgow` `U1`/`U30`.
- **S+ remains open.**
