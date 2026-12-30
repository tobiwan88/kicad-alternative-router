# Wave 8.15 — wide-spoke thermal extension and edge-containment fix

## Code changes and LOC

- `crates/router-cpu/src/plane/thermal.rs` (**196 LOC**):
  - Removed the wide-spoke `min_extension_nm.max(width / 2)` overshoot in `spoke_rays`, extending rays past the thermal moat by exactly `min_extension_nm`.
  - Updated `ThermalSite::new` to pass `r.pitch + r.pitch / 2` to `spoke_rays`.
  - Updated `contained` to check `[-min_half, 0.0, min_half]` with `min_half = (min_thick / 2).min(s.width_nm / 2)` and compare `dist_pt_polygon_boundary` directly against `min_copper_edge_clearance_nm` without double-counting half-width.
  - Factored repeated positive-fallback logic (`if v > 0 { v } else { fallback }`) into `pos_or`.
  - Left `crates/router-cpu/src/plane/raster.rs` untouched (Option A).
- Extracted two reserve/feedback tests into `crates/router-cpu/src/plane/tests/reserve.rs` (**49 LOC**, wired via `crates/router-cpu/src/plane/tests.rs`, **145 LOC**).
- Updated `raster_spokes_extend_by_exact_margin_without_wide_spoke_overshoot` and added `wide_diagonal_spokes_survive_minor_polygon_corner_clip_when_core_fits` (`pad.corner_r_nm = 1_500_000`, `p.min_thickness_nm = 200_000`) in `crates/router-cpu/src/plane/tests/thermal.rs` (**199 LOC**).
- All 11 checked files in `plane/thermal.rs`, `plane/tests.rs`, and `plane/tests/*.rs` are `<= 199` LOC.

## Serial diagnostic runs (Wave 8.15)

All runs used `--trace-thermals` and fresh stems under `benchmarks/runs/w815/` with the release `kicad-router` binary. No speed claims are made from traced runs.

| Board / Run | Opens | Thermal errors | Geom errors | Drill overlaps | Vias | Wire mm | Stitch | Reconnects | Risk (pred) | Route ms |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `crabby_1s` `w87/portfolio` | 3 | 4 | 0 | 0 | 463 | 2311.211 | 19 | — | 46 | 19800.37 |
| `crabby_1s` `w815/port_base` | 3 | 4 | 0 | 0 | 463 | 2311.211 | 19 | 0 | 44 | 22714.09 |
| `crabby_1s` `w87/fixed` (`split_plane_6`) | 6 | 5 | 0 | 0 | 451 | 2131.773 | 26 | — | 35 | 24835.96 |
| `crabby_1s` `w815/fixed_base` (`split_plane_6`) | 6 | 5 | 0 | 0 | 451 | 2131.773 | 26 | 0 | 33 | 30229.23 |
| `crabby_1s` `w814/port_reconnect` | 2 | 6 | 0 | 0 | 463 | 2315.318 | 19 | 1 | 46 | 23360.49 |
| `crabby_1s` `w815/port_reconnect` | 2 | 6 | 0 | 0 | 463 | 2315.318 | 19 | 1 | 44 | 23856.55 |
| `crabby_1s` `w814/fixed_reconnect` | 6 | 4 | 0 | 0 | 451 | 2136.725 | 26 | 1 | 35 | 30542.06 |
| `crabby_1s` `w815/fixed_reconnect` | 6 | 5 | 0 | 0 | 451 | 2131.773 | 26 | 0 | 33 | 30306.81 |
| `crabby_face` `w814/face_base` (`split_m1_fast`) | 0 | 0 | 0 | 0 | 164 | 453.729 | 11 | 0 | 9 | 1036.50 |
| `crabby_face` `w815/face_base` (`split_m1_fast`) | 0 | 0 | 0 | 0 | 164 | 453.729 | 11 | 0 | 9 | 740.12 |

`thermal_bridges` was `0` on all five `w815` runs.

### KiCad pad, lock, thermal, zone, and copper audits

- `w87/portfolio -> w815/port_base`: `lost=[]`, `gained=[]`, `locks={}`, `thermal_added={}`, `thermal_removed={}`, `changed_zones=0`, `changed_copper_nets=0`.
- `w87/fixed -> w815/fixed_base`: `lost=[]`, `gained=[]`, `locks={}`, `thermal_added={}`, `thermal_removed={}`, `changed_zones=0`, `changed_copper_nets=0`.
- `w814/port_reconnect -> w815/port_reconnect`: `lost=[]`, `gained=[]`, `locks={}`, `thermal_added={}`, `thermal_removed={}`, `changed_zones=0`, `changed_copper_nets=0`.
- `w814/face_base -> w815/face_base`: `lost=[]`, `gained=[]`, `locks={}`, `thermal_added={}`, `thermal_removed={}`, `changed_zones=0`, `changed_copper_nets=0`, `CP=True`.
- `w815/fixed_base -> w815/fixed_reconnect`: identical (`reconn=0`, `changed_copper_nets=0`, `changed_zones=0`).
- `w814/fixed_reconnect -> w815/fixed_reconnect`: `lost=[]`, `gained=[]`, `locks={}`; stopped firing the unnecessary five-segment `F.Cu` `/VBAT_IN` reconnect (`planar_mm: 6.192796 -> 1.240105`, `vias: 2 -> 2`), restoring `w87/fixed`'s existing `F.Cu` `J4.2` thermal error (`4 -> 5`). Zone `853e1832-8dd3-48e1-8bf5-f3c2c67f0e34` kept outline count `37` (area delta `+42,614` nm²).
- `w815/port_base -> w815/port_reconnect`: `lost=[]`, `gained=['/VBAT_IN']`, `locks={}`, added four `F.Cu` `/VBAT_IN` segments (`planar_mm: 2.270932 -> 6.377381`, `vias: 1 -> 1`), unmasking `J4.2`'s two existing isolated-island thermal errors (`F.Cu` `1d8bc262-...` and `In2.Cu` `fb47664d-...`, `4 -> 6`). Zone `853e1832-8dd3-48e1-8bf5-f3c2c67f0e34` kept outline count `36` (area delta `+44,824,480` nm²).

## `J4.2` (`/VBAT_IN`) and `J4.1` (`/CELL_NEG`) thermal-trace comparison

All `benchmarks/thermal_trace.py` matches on `w815` were `unique` (`observed=249`).

| Run | Site | Layer | Before Wave 8.15 (`static`/`routed`/`isolated`) | Wave 8.15 (`static`/`routed`/`isolated`) | KiCad DRC |
|---|---|---|---|---|---|
| `port_base` | `J4.2` | `F.Cu` | `0 / 0 / false` | `3 / 1 / false` | suppressed (open net) |
| `port_base` | `J4.2` | `In2.Cu` | `0 / 0 / false` | `4 / 2 / false` | suppressed (open net) |
| `port_reconnect` | `J4.2` | `F.Cu` | `0 / 0 / false` | `3 / 1 / false` (`insufficient`) | `isolated` |
| `port_reconnect` | `J4.2` | `In2.Cu` | `0 / 0 / false` | `4 / 2 / false` (`no_predicted_fault`) | `isolated` |
| `fixed_base` / `fixed_reconnect` | `J4.2` | `F.Cu` | `0 / 0 / false` | `3 / 2 / true` (`isolated`) | `isolated` (exact match) |
| `fixed_base` / `fixed_reconnect` | `J4.2` | `In2.Cu` | `0 / 0 / false` | `4 / 4 / false` | connected |
| `port_base` / `port_reconnect` | `J4.1` | `F.Cu` | `3 / 1 / false` | `4 / 2 / false` | none |
| `port_base` / `port_reconnect` | `J4.1` | `In2.Cu`, `In3.Cu` | `3 / 2 / false` | `4 / 4 / false` | none |
| `fixed_base` / `fixed_reconnect` | `J4.1` | `F.Cu` | `3 / 1 / false` | `4 / 3 / true` | none |
| `fixed_base` / `fixed_reconnect` | `J4.1` | `In2.Cu`, `In3.Cu` | `3 / 3 / false` | `4 / 4 / false` | none |

On `fixed_base` and `fixed_reconnect`, `J4.2 F.Cu` now matches KiCad uniquely as `isolated`, and `J4.2 In2.Cu` predicts connected (`4/4`), eliminating the spurious `fixed_reconnect` edit seen in Wave 8.14. Predicted thermal fault counts dropped `46 -> 44` (portfolio) and `35 -> 33` (`split_plane_6`).

## Remaining model gaps (out of scope for Wave 8.15)

1. **`plane/raster.rs` (`Raster::new`) corner over-erosion:** at `min_thickness_nm = 250_000`, `pitch = (250_000 / 3).clamp(25_000, 75_000) = 75_000` yields opening kernel `size = ceil(250_000 / 75_000) = 4` (`300_000 nm` effective opening > `250_000 nm`), eroding `J4.2 F.Cu`'s top-right corner (`static=3` instead of `4`, and `routed=1` `insufficient` on `port_reconnect` where KiCad reports `isolated`).
2. **`plane/support.rs` (`ThermalSupport::finish_pour`) single-pad pour skip:** skips pours with only one contacted pad even when cross-layer vias connect that pour to another pad (as on `J4.2 In2.Cu` for `/VBAT_IN`, where `F1.1` is SMD on `F.Cu`), so `port_reconnect` reports `J4.2 In2.Cu` as `no_predicted_fault` (`available=2, isolated=false`) where KiCad reports `isolated`.

## Verdict

The default `plane/thermal.rs` fix is verified with zero regressions across all `crabby_1s` and `crabby_face` controls and eliminates the spurious `fixed_reconnect` trigger on `split_plane_6`. Keep `--p6-plane-reconnect` experimental and off by default; S+ remains open.
