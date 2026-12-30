# Wave 8.16 — cross-layer thermal support, reconnect thermal guard, and exact spoke containment

## Code changes and LOC

All Wave 8.16 touched/new `.rs` files in `crates/router-cpu/src/plane/` are `<= 200` LOC (untouched `raster.rs`: 209, `joint.rs`: 204):

| File | LOC | Summary |
|---|---:|---|
| `crates/router-cpu/src/plane/copper.rs` | 188 | Reusable `CopperGraph` uniting islands, overlapping pours, segments, and vias (never bridging through pads) with `root_pads` tracking cross-layer pad touches and layer-bounds guards (`max_layers > 0`) |
| `crates/router-cpu/src/plane/support.rs` | 68 | Deferred single-pad pour exemption and independent pad-support evaluation via `CopperGraph` (removed `finish_pour()`) |
| `crates/router-cpu/src/plane/islands.rs` | 176 | Records all non-starved thermal sites across pours so cross-layer anchors work even on single-island pours |
| `crates/router-cpu/src/plane/anchor_sites.rs` | 90 | Uses `CopperGraph::roots_with_other_pad` so anchor candidates see cross-layer pad support |
| `crates/router-cpu/src/plane/guard/{mod.rs,contacts.rs}` | 109 / 146 | Uses `CopperGraph` for multi-segment/via chains in `ContactedCopper` snapshots |
| `crates/router-cpu/src/plane/trial.rs` | 89 | Reuses `CopperGraph` instead of removed `copper_groups` |
| `crates/router-cpu/src/plane/reconnect.rs` | 177 | Added `actionable_starved` check rejecting reconnects that make a formerly singleton starved thermal site electrically reachable; hoisted `protected_copper` outside the net loop; stops on budget exhaustion; tries ordered alternative pairs within `MAX_ATTEMPTS` |
| `crates/router-cpu/src/plane/reconnect_task.rs` | 66 | Extracted `ordered_open_pairs` and `make_task` |
| `crates/router-cpu/src/plane/thermal.rs` | 200 | Zero-only `thermal_min_spokes` fallback (`1` preserved, `0 -> 2`); board-cutout `min_copper_edge_clearance_nm` enforcement; separated physical bridge from extended `1.5 * pitch` raster probe with zero-width `tail` continuity check; replaced `25_000 nm` sampling in `contained()` with exact `seg_in_poly` edge-intersection/distance checks |
| `crates/router-cpu/src/geometry/connectivity/partition.rs` | 313 | Normalized reversed via spans (`min`/`max`) to match `CopperGraph` |
| `crates/router-cpu/src/plane/tests/{thermal,thermal_edges,support_cross,reconnect_guards}.rs` | 200 / 181 / 137 / 139 | Regression tests for all Wave 8.16 and Astra low fixes (plus `plane/tests.rs`: 148) |

No board, net, or pad names are hardcoded. All experimental CLI flags remain off by default.

## Astra low review findings and fixes

Independent read-only review (`gpt-6.3-astra`, `low`) returned **0 P0**, **1 P1**, and **2 P2** findings on the initial Wave 8.16 diff — all fixed and verified in `w816_v2`:

1. **P1 — Probe fallback continuity across an obstacle (`plane/thermal.rs`):** when falling back from an eroded physical endpoint `ray.bx_nm` to `probe.bx_nm`, validated continuity along the zero-width `tail` segment (`contained(board, p, &tail) && clear(board, drc, p, &tail)`). Writing the concave-slit regression test (`10_000 nm` slit at `5_780_000..5_790_000`) also exposed a `25_000 nm` discrete sampling gap in `contained()`; replaced sampling with exact `seg_in_poly` (`point_in_polygon` endpoints + `segments_intersect` / `dist_seg_seg` against all polygon edges). Regression: `probe_fallback_rejects_separating_obstacle_across_eroded_endpoint`.
2. **P2 — Reversed blind-via span mismatch (`geometry/connectivity/partition.rs`):** normalized `lo`/`hi` with `min`/`max` and guarded `nl > 0` (plus `max_layers > 0` in `plane/copper.rs`). Regression: `reversed_via_span_matches_between_copper_graph_and_net_partition`.
3. **P2 — Abandoned net after nearest-pair failure (`plane/reconnect.rs`, `reconnect_task.rs`):** replaced `closest_open_pair` with `ordered_open_pairs` so alternative pairs are tried within `MAX_ATTEMPTS`.

## Serial multi-board verification (`benchmarks/runs/w816_v2/`)

All runs used the release `kicad-router` binary. Traced single-pass runs — no speed claims are made.

| Board / Run | Arm | Opens | Thermal | Geom | Ovlp | Vias | Wire mm | Stitch | Reconn | Risk | Route ms |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `crabby_1s` `w816_v2/port_base` | `split_plane_8` | 3 | 4 | 0 | 0 | 463 | 2311.211 | 19 | 0 | 45 | 22835.01 |
| `crabby_1s` `w816_v2/port_reconnect` | `split_plane_8` | 3 | 4 | 0 | 0 | 463 | 2311.211 | 19 | 0 | 45 | 23577.14 |
| `crabby_1s` `w816_v2/fixed_base` | `split_plane_6` | 6 | 5 | 0 | 0 | 450 | 2131.773 | 25 | 0 | 32 | 30572.37 |
| `crabby_1s` `w816_v2/fixed_reconnect` | `split_plane_6` | 6 | 5 | 0 | 0 | 450 | 2131.773 | 25 | 0 | 32 | 30898.26 |
| `crabby_face` `w816_v2/face_base` | `split_m1_fast` | 0 | 0 | 0 | 0 | 164 | 453.729 | 11 | 0 | 7 | 739.30 |
| `tanksync_rx_11ca70b935` `w816_v2/tanksync_rx` | `2l_high_repair` | 0 | 0 | 0 | 0 | 14 | 1202.798 | 0 | 0 | 2 | 1605.23 |
| `olimex_esp32_poe_m2` `w816_v2/olimex_base` | `split_plane_8` | 28 | 14 | — | 0 | 382 | 2576.135 | 4 | 0 | 131 | 26292.58 |

### KiCad audits (`w815` → `w816_v2`)

- `w815/port_base -> w816_v2/port_base`: `lost=[]`, `gained=[]`, `locks={}`, `th+={}`, `th-={}`, `net_diffs={}`.
- `w815/fixed_base -> w816_v2/fixed_base`: `lost=[]`, `gained=[]`, `locks={}`, `th+={}`, `th-={}`; removed one unnecessary `/VBAT_IN` stitching via `(129.938, 61.487)` (`vias: 451 -> 450`, `planar_mm: 1.240105` unchanged; verified in `w816`: zero zone outline-count changes, 4 inner zones gained `+1.017..1.023 mm²`).
- `w816_v2/port_base -> w816_v2/port_reconnect`: identical (`reconn=0`, `net_diffs={}`); the Wave 8.15 `4 -> 6` thermal-unmasking regression on `/VBAT_IN` is eliminated.
- `w816_v2/fixed_base -> w816_v2/fixed_reconnect`: identical (`reconn=0`, `net_diffs={}`).
- `w815/face_base -> w816_v2/face_base`: identical (`CP=True`, `risk: 9 -> 7`, `net_diffs={}`).
- `tanksync_rx_11ca70b935`: `CP=True` (`14` vias, `1202.798 mm`, vs `w815_controls` `23` vias, `1210.271 mm`).

### Thermal-trace accuracy (`benchmarks/thermal_trace.py`)

- `w816_v2/port_base`: `obs=249, pred=45, kicad=4, uniq=4, caught=4`. **`J4.2 In2.Cu`** now predicts `(2, True)` (`isolated=true`, was `(2, False)` in Wave 8.15); `J4.2 F.Cu` stays `(1, False)`.
- `w816_v2/fixed_base`: `obs=249, pred=32, kicad=5, uniq=5, caught=5`. **`J4.2 F.Cu`** now predicts `(3, True)` (exact 3-spoke isolated match with KiCad); `J4.2 In2.Cu` predicts `(4, False)`.
  - **`J4.1 F.Cu` negative control note:** `J4.1 F.Cu` (`/CELL_NEG`) still predicts `(3, True)` on `fixed_base` because `CELL_NEG F.Cu` (`8514de77`) has two disconnected outlines (`outline[1]` around `J4.1` and `outline[0]` around `Q1`/`R64`/`U11`), while KiCad reports no thermal error on `J4.1`.
- `w816_v2/olimex_base`: `obs=100, pred=71, kicad=14, uniq=14, caught=9`. All 5 misses (`LAN_CON1.0` on `F.Cu`/`In1.Cu`/`In2.Cu`, `C1.2 B.Cu`, `C7.2 B.Cu`) are `insufficient` where Rust predicts `static=2..3, routed=2` — pointing directly at Wave 8.17 (`Raster::new` quantization).

## Verdict

All Wave 8.16 and Astra low fixes are verified with zero regressions across `crabby_1s`, `crabby_face`, `tanksync_rx_11ca70b935`, and `olimex_esp32_poe_m2`. Keep `--p6-plane-reconnect` experimental and off by default. Proceed to **Wave 8.17** (`plane/raster.rs` opening quantization).
