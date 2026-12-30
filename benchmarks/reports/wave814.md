# Wave 8.14 — KISS/lean refactor and opt-in split-plane trace reconnect

## Stage 1 — KISS & lean refactor (soft limit 200 LOC)

Split oversized Wave 8 modules into focused single-responsibility submodules with zero behavior change (removed duplicate `rejects_signal_bisecting_foreign_outer_pour` from `plane/guard.rs`, keeping it in `plane/tests/guard.rs`):

| Area | Files | Max LOC |
|---|---|---:|
| `pipeline/verify/` (`mod.rs`, `polish.rs`, `planes.rs`) | 3 (was 488 LOC single file) | 187 |
| `plane/guard/` (`mod.rs`, `contacts.rs`) | 2 (was 265 LOC single file) | 141 |
| `plane/anchor*.rs` (`anchor.rs`, `anchor_sites.rs`) | 2 (was 282 LOC single file) | 197 |
| `pipeline/retry/` (`mod.rs`, `route.rs`, `shift.rs`, `probe.rs`, `early.rs`, `mask.rs`) | 6 (was 301 LOC `retry.rs` + helpers) | 192 |
| `window_opt/net_evict/` (`mod.rs`, `reconnect.rs`, `branch.rs`) | 3 (was 360 LOC `mod.rs` + `branch.rs`) | 200 |
| `plane/tests.rs` + `plane/tests/` (`anchor`, `bridge`, `guard`, `joint`, `reconnect`, `relief`, `support`, `thermal`) | 9 (was 476 LOC `tests.rs` + 369 LOC `anchor.rs` + 211 LOC `guard.rs`) | 197 |
| `plane/reconnect.rs` (new in Stage 2) | 1 | 199 |

Every file in this 26-file set is `<= 200` LOC (well under the 500 LOC hard limit).

## Stage 2 — opt-in `--p6-plane-reconnect`

Added `ReconnectCtx` and `reconnect_split_planes` in `crates/router-cpu/src/plane/reconnect.rs` behind `--p6-plane-reconnect` (default `false`, conflicts with `--p6-off` and `--no-island-stitching`). No board, net, or pad names are hardcoded.

- Reuses `pipeline/retry/route.rs::search_local_roi` (zero duplication with `Retry`) at pitches `[100_000, 75_000]` nm with `via_cost >= 2_000` to prefer same-layer trace bridges.
- Runs after `stitch_orphan_islands` and before `retry_unrouted` on any unprotected plane net where `NetPartition::of_with_islands` reports `> 1` component (capped at 8 attempts).
- Validates every candidate inside `DrcTxn`: allowed layers/vias, DRC legality, `clears_other_thermal_pads` (no shortcut across a third thermal pad), no coincident/overlapping pad vias unless allowed, strict partition shrink + preservation, and `PlaneGuard`.
- Unit tests in `crates/router-cpu/src/plane/tests/reconnect.rs` cover slot reconnection where stitching cannot bridge, forbidden layer / inferred clock protection, third thermal pad shortcut rejection, and foreign-pour split rollback. CLI flag test added in `crates/router-cli/src/phase6_args/tests.rs`.

## Serial diagnostic runs (Wave 8.14)

All runs used `--trace-thermals` and fresh stems under `benchmarks/runs/w814/`. No speed claims are made from traced runs.

| Board / Run | Opens | Thermal errors | Geom errors | Drill overlaps | Vias | Wire mm | Reconnects | Changed nets vs base |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `crabby_1s` `w87/portfolio` (baseline) | 3 | 4 | 0 | 0 | 463 | 2311.211 | — | — |
| `crabby_1s` `port_reconnect` (`+reconnect`) | 2 | 6 | 0 | 0 | 463 | 2315.318 | 1 | 1 (`/VBAT_IN`) |
| `crabby_1s` `w87/fixed` (`split_plane_6` baseline) | 6 | 5 | 0 | 0 | 451 | 2131.773 | — | — |
| `crabby_1s` `fixed_reconnect` (`split_plane_6 +reconnect`) | 6 | 4 | 0 | 0 | 451 | 2136.726 | 1 | 1 (`/VBAT_IN`) |
| `crabby_face` `face_base` (`split_m1_fast`) | 0 | 0 | 0 | 0 | 164 | 453.729 | 0 | — |
| `crabby_face` `face_reconnect` (`+reconnect`) | 0 | 0 | 0 | 0 | 164 | 453.729 | 0 | 0 |

### `J4.2` (`/VBAT_IN`) root-cause diagnosis

- **`unrouted.kicad_pcb`:** `J4.2` (`3.0×3.0 mm` circle PTH, `angle=45°`, `gap=0.5 mm`, `width=1.0 mm`) has 0 KiCad errors and 0 opens; its bottom 45° spokes reach `outline[0]` (`y=60.32..64.80`) on `F.Cu` and `In2.Cu`.
- **`w87/portfolio` -> `port_reconnect`:** `VIA /TOF_INT (127.825, 62.350)`, `SEG /TOF_INT`, and `VIA /GND (130.266, 61.067)` pushed both `F.Cu` and `In2.Cu` `outline[0]` back to `y >= 61.52`, disconnecting `J4.2` from `F1.1` (KiCad reported 1 `unconnected_item` and suppressed `starved_thermal` on `J4.2`). `port_reconnect` added four `F.Cu` segments `(128.5,60.0)->(128.5,62.1)->(128.7,62.3)->(128.7,63.8)->(128.8,64.0)` (`+4.106 mm` wire, `0` vias, `lost=[]`, `gained=['/VBAT_IN']`, `locks={}`, `changed_zones={}`), closing `/VBAT_IN` (`3 -> 2` opens; remaining: `/R_Y`, `/USB_PG_N`) and unmasking `J4.2`'s two existing isolated-island thermal errors (`F.Cu`: 2 spokes to isolated island; `In2.Cu`: 3 spokes to isolated island -> `starved_thermal: 4 -> 6`).
- **`w87/fixed` -> `fixed_reconnect`:** `w87/fixed` already had `J4.2` connected on `In2.Cu` and reported `starved_thermal` on `F.Cu` (`3 spokes connected to isolated island`). Adding five `F.Cu` segments `(128.5,60.0)->(128.5,60.2)->(129.8,61.5)->(129.8,62.8)->(128.8,63.8)->(128.8,64.0)` (`+4.953 mm` wire, `0` vias, `lost=[]`, `gained=[]`, `locks={}`, `changed_zones={}`) removed that `F.Cu` `starved_thermal` finding (`5 -> 4`, `unconn: 6 -> 6`).
- **`crabby_face` clean control:** identical `CP=True` output (`0` opens, `0` errors, `0` overlaps, `0` changed nets, `0` lock changes, `0` thermal diffs, `plane_reconnects=0`).
- **Rust thermal-spoke bug queued for Wave 8.15:** Rust predicted `static=0, routed=0` spokes on `J4.2` even on `unrouted`, which explains both the Wave 8.7 misclassification and why `fixed_reconnect` fired on an already-connected `In2.Cu` net. In `crates/router-cpu/src/plane/thermal.rs:79`, `outer.saturating_add(min_extension_nm.max(width / 2))` adds `width / 2 = 0.5 mm` for `J4.2`'s `1.0 mm`-wide spoke, pushing the endpoint to `r = 2.5 mm` (`x = 130.268 > 130.20`, outside the `/VBAT_IN` zone polygon).

## Verdict

Keep `--p6-plane-reconnect` experimental and off by default. It closes `/VBAT_IN` cleanly without touching any other net or clean controls, but on `crabby_1s` unmasking `J4.2`'s isolated-island thermal errors raised `starved_thermal` from `4` to `6`. Two extra `port_reconnect` repeats were deferred until **Wave 8.15** fixes the `plane/thermal.rs` wide-spoke overshoot bug.

Checks: `cargo fmt --all -- --check`, `cargo clippy --workspace --all-targets -- -D warnings`, `cargo test --workspace`, `scripts` Python tests, `benchmarks` Python tests, and release `kicad-router` build. No commits or pushes.
