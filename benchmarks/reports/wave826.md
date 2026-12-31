# Wave 8.26 — Standard KiCad `.kicad_dru` Type-Condition Rules & Explicit NPTH Metadata

## Root cause

All 16 KiCad DRC `clearance` violations on `rp_micro_a7baf36025` came from the project's JLCPCB 2L `.kicad_dru` rule:

- `A.Type =='Pad' && B.Type =='Track'` `(constraint clearance (min 0.2mm))` was ignored while the router used only the DSN/global clearance (`0.127 mm`).
- Real KiCad DRC evaluates custom rules in `(priority N, reverse-declaration)` order and distinguishes `Pad_Type` (`'Through-hole'`, `'NPTH, mechanical'`, `'NPTH'`) from `Type` (`'Track'`, `'Pad'`, `'Via'`, `'Zone'`). Rules using invalid `A.Type == 'Through-hole'` in the 2022 JLCPCB template are ignored by KiCad itself.

## Changes implemented

- **Disjoint `.kicad_dru` type-condition parser (`crates/dsn-ses-io/`):**
  - `dru_types/mod.rs` (81 LOC): `DruTypeRules` with disjoint leaf buckets — 6 clearance leaves (`pad_to_track`, `track_to_track`, `via_to_track`, `pad_to_via`, `via_to_via`, `zone_clearance`), 14 hole-clearance leaves (`{pth,npth}_{track,via}_{inner,outer}_nm`, `via_{track,pad,via}_{inner,outer}_nm`), 3 edge leaves (`track_edge`, `via_edge`, `zone_edge`), 5 hole-to-hole leaves (`via_same_net`, `via_diff_net`, `via_pth_same_net`, `via_pth_diff_net`, `via_npth`), and 3 minimums (`min_track_width`, `min_via_diameter`, `min_via_drill`).
  - `dru_types/parse.rs` (315 LOC): strict structural `parse_type_cond` (quotes, swapped `A`/`B`, `Pad_Type` vs `Type`, `Net`/`NetCode`, rejecting `||`, `!`, and extra predicates) and strict structural `parse_same_ref_cond` (requiring both `A.Reference` and `B.Reference` with equal non-empty value, optional matching `A/B.Type == 'Pad'` and `Net`/`NetCode !=`, zero extra restrictions).
  - `dru_types/apply.rs` (299 LOC) & `dru_types/hole.rs` (256 LOC): `TypeRulePriorities` + `set_p` resolving `(priority N)` and reverse-declaration order across overlapping rule scopes (including global clearance and unconditional `(layer inner)`/`(layer outer)` `hole_clearance`).
  - `dru.rs` (444 LOC): `(priority N)` parsing, finite `MAX_LEN_NM = 1e15` guard in `parse_length_nm`, layer-scope guard on unconditional clearance, `legacy_has_extra_restriction` on `net_hole_clearances` / `class_pair_clearances`, and `parse_same_ref_cond` replacing loose substring matching.
  - `dru_types/tests.rs` (229 LOC): JLCPCB `rp_micro` template, swapped sides, inner/outer scopes, cross-scope priority/reverse-declaration, PTH vs NPTH and same-net vs diff-net via-to-pad `hole_to_hole`, extreme/non-finite lengths, and legacy broadening rejection.
- **Explicit NPTH metadata & `BoardIR` helpers (`scripts/`, `crates/grid-core/`):**
  - `scripts/kicad_board_io.py` & `scripts/test_board_meta.py`: emits explicit `"is_npth": bool(attr == pcbnew.PAD_ATTRIB_NPTH)` in board metadata.
  - `crates/grid-core/src/ir.rs`: added `#[serde(default)] pub is_npth: bool` on `PadIR` and `Option<bool>` on `MetaPadJson` (legacy fallback `is_through_hole && drill_nm > 0 && layer_mask == 0`).
  - `crates/grid-core/src/type_rules.rs` (375 LOC): `TypeRules` leaf buckets, `is_npth_pad`, exact mixed-size `via_pair_hole_reach_nm(vr1, dr1, vr2, dr2, hc) = max(dr1 + vr2, dr2 + vr1) + hc`, `vias_share_inner_layer`, and `BoardIR` single-source-of-truth helpers including `via_pad_hole_to_hole_nm(pad, same_net)`.
  - `crates/grid-core/src/grid.rs` & `grid_type_tests.rs` (269 LOC): per-layer `static_obs_bits` / `fixed_vias` stamping, default-parity guards, saturating `span_cells` bounds, typed via-to-pad `hole_to_hole` in Sections 3 and 5, and `pad.net_id == 0` scoping of foreign-only via clearance rules in Section 3 `via_block_bits` so net-carrying PTH pads do not over-block same-net vias.
- **Exact DRC & router consumers (`crates/drc-check/`, `crates/router-cpu/`):**
  - `crates/drc-check/src/lib.rs`, `tests_type_rules.rs` (350 LOC), `tests_type_scopes.rs` (261 LOC): `max_clr` / `max_rule_clr_nm` include `max_type_clearance_nm()`; saturating margins/query boxes; all segment and via checks use `BoardIR` leaf helpers, `via_pad_hole_to_hole_nm(pad, same_net)`, and `via_pair_hole_reach_nm`.
  - `crates/router-cpu/src/geometry/{commit.rs,commit_tests.rs}` (135 / 183 LOC): candidate-to-candidate via validation enforces typed `via_via_hole_to_hole_nm(same_net)`, `via_via_clearance_nm`, and `via_pair_hole_reach_nm`.
  - Consumers updated: `pipeline/dyn_stamp.rs`, `pipeline/dyn_stamp/{tests.rs,tests_spatial.rs}`, `pipeline/ripup.rs`, `capacity/channel.rs`, `window_opt/{raster.rs,legacy_raster.rs,tests_v2.rs}`, `shove/geom.rs`, `escape/shield.rs`, `diff_pair/expand.rs`, `plane/{raster_static.rs,thermal.rs}`.

## Reviews & quality gate

- [Astra low review: Wave 8.26](t3-thread://v2/c492d585-cf0e-426d-b888-e45cbd33a011/thread:delegated-task:command%3Amcp%3Aa52e7a24-d20e-4b93-b62c-1334c83fd58b%3Adelegate-task%3Acc9c09c6-0720-4d22-8e90-bcf68f6e5c3b) — 5 P1, 3 P2 (resolved in v2).
- [Astra low re-review: Wave 8.26 v2](t3-thread://v2/c492d585-cf0e-426d-b888-e45cbd33a011/thread:delegated-task:command%3Amcp%3Aa52e7a24-d20e-4b93-b62c-1334c83fd58b%3Adelegate-task%3A97f1fa74-b523-4c7d-9dda-465a7cd5271f) — 2 P1, 2 P2 (resolved in v3).
- [Astra low re-review v3: Wave 8.26](t3-thread://v2/c492d585-cf0e-426d-b888-e45cbd33a011/thread:delegated-task:command%3Amcp%3Aa52e7a24-d20e-4b93-b62c-1334c83fd58b%3Adelegate-task%3Ab24eff9c-7f5c-4355-b4e5-2d3aa8c1ba09) — 1 P1, 2 P2 (resolved in v4: 3 disjoint via-to-pad `hole_to_hole` leaves + `dru_types/hole.rs`, `grid.rs` Sections 3 & 5 typed `hole_to_hole`, strict `parse_same_ref_cond`).
- [Astra low re-review v4: Wave 8.26](t3-thread://v2/c492d585-cf0e-426d-b888-e45cbd33a011/thread:delegated-task:command%3Amcp%3Aa52e7a24-d20e-4b93-b62c-1334c83fd58b%3Adelegate-task%3A6b982099-a11e-49ba-b33c-060b132286e5) — **0 P0, 0 P1, 0 P2** (clear to commit). Residual note: a stricter same-net-only PTH spacing rule relies on exact DRC because the shared grid uses `min(same, diff)` and exempts the owning net.
- [Astra low delta review v4b: Wave 8.26](t3-thread://v2/c492d585-cf0e-426d-b888-e45cbd33a011/thread:delegated-task:command%3Amcp%3Aa52e7a24-d20e-4b93-b62c-1334c83fd58b%3Adelegate-task%3A03480acd-e52f-423f-8647-3f8570288466) — **0 P0, 0 P1, 0 P2** (clear to commit for Section 3 `pad.net_id == 0` scoping + test).
- **Post-v4b quality gate:** `cargo fmt --all -- --check`, `cargo clippy --workspace --all-targets -- -D warnings`, **432** Rust tests (`25+20+1+62+5+15+297+7`), **63** Python script tests, **72** Python benchmark tests, `cargo build --release -p router-cli` (`29.06s`), zero new `clippy::too_many_arguments` suppressions, all new/split `.rs` files `< 500` LOC (pre-existing `drc-check/src/lib.rs`, `grid-core/src/grid.rs`, and `grid-core/src/ir.rs` remain `> 500` LOC).

## Serial 8-board verification (`benchmarks/runs/w826_final/` vs `w825/`)

Single-pass release runs with `--router-bin target/release/kicad-router --allow-drc-fail` (TankSync holdouts excluded; single-pass runs do not establish formal speedup claims). `cu_eq` compares routed `(segment ...)` and `(via ...)` sets ignoring UUIDs. Before the v4b Section 3 `pad.net_id == 0` fix (`w826/`), `crabby_1s` `fixed_base` shifted to `unconn=5, drc=2` (`+8.9s`) and `port_base` shifted two corners by 1 cell (`unconn=3, drc=5`); after v4b, **7/7** baseline boards match `w825` bit-for-bit.

| Run | Unconn | DRC | Geom | Th | Ovlp | Vias | Wire mm | `w825 → w826_final` route ms | `cu_eq` | CP | `by_type` (`w826_final`) |
|---|---:|---:|---:|---:|---:|---:|---:|---|---:|---:|---|
| `rp_micro_base` | `20→20` | **`24→8`** | **`23→7`** | `1→1` | `0` | `59→66` | `428.937→486.687` | `1892.0→1926.1` | False | False | `{'courtyards_overlap': 6, 'footprint_type_mismatch': 1, 'starved_thermal': 1}` |
| `tier1_base` | `0→0` | `0→0` | `0→0` | `0→0` | `0` | `27→27` | `368.147→368.147` | `555.8→527.4` | **True** | **True** | `{}` |
| `raiden_base` | `25→25` | `0→0` | `0→0` | `0→0` | `0` | `137→137` | `622.021→622.021` | `2739.2→2669.5` | **True** | False | `{}` |
| `bunny_base` | `0→0` | `0→0` | `0→0` | `0→0` | `0` | `487→487` | `3010.009→3010.009` | `23755.2→23436.8` | **True** | **True** | `{}` |
| `ddr5_base` | `12→12` | `0→0` | `0→0` | `0→0` | `0` | `280→280` | `899.523→899.523` | `12677.3→12454.9` | **True** | False | `{}` |
| `fixed_base` | `6→6` | `5→5` | `0→0` | `5→5` | `0` | `447→447` | `2131.773→2131.773` | `23718.0→23842.1` | **True** | False | `{'starved_thermal': 5}` |
| `port_base` | `3→3` | `4→4` | `0→0` | `4→4` | `0` | `459→459` | `2311.211→2311.211` | `18894.8→19063.7` | **True** | False | `{'starved_thermal': 4}` |
| `cynthion_base` | `45→45` | `14→14` | `11→11` | `3→3` | `0` | `945→945` | `3367.863→3367.863` | `46082.1→45679.2` | **True** | False | `{'courtyards_overlap': 5, 'footprint_type_mismatch': 3, 'starved_thermal': 3, 'copper_edge_clearance': 3}` |

Exact KiCad `GetEffectivePolygon(lyr)` center-inside-SMD-pad counts on `w826_final` (including large/thermal pads): `tier1_base=0`, `ddr5_base=0`, `raiden_base=2` (`U2.4`, `Y2.2`), `rp_micro_base=2` (`U3.2`, `U2.3`, down from `3` in `w825` where `R2.1` was also hit), `fixed_base=3`, `port_base=4`, `bunny_base=9`, `cynthion_base=15`.

## Next steps

- **`rp_micro_a7baf36025`:** `clearance` violations eliminated (`16 → 0`); remaining `8` DRC errors are `6` `courtyards_overlap`, `1` `footprint_type_mismatch`, and `1` `starved_thermal` (plus `20` opens).
- **S+ remains open.** Next (**Wave 8.27**): fine-pitch QFN / perimeter-array detection and tap-port escape (targeting `raiden_6e44df155e` `25` opens, `rp_micro` `20` opens, `glasgow_revC3` `49` opens, and `cynthion` `45` opens).
