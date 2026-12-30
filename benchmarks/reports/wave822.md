# Wave 8.22 (Reverted Experiment) — Main-Grid `AvoidZone` and Local Sub-Branch Cut

## Hypothesis tested

Extend `--p6-escape-repair` with:
- `AvoidZone` + multi-pad `steiner_goal_pads` support in `search_main_grid` / `route_attempt` (removing the `s.avoid.is_empty()` restriction on main-grid fallback),
- `local_mutable_cut` (`LOCAL_CUT_RADIUS_NM = 3.5 mm`) with zero-floating-copper closure and fixed-copper protection (`Err("b_fixed")`) for nets with `> 6` pads (up to `MAX_BLOCKER_PADS = 32`) and for `<= 6`-pad nets exceeding `16` segs / `4` vias,
- `prune_net_spurs_in_txn` after local-cut reconnect, and a `b_splits` pre-check in `escape_repair.rs`.

## Review and pre-run gate

- **Astra low review:** [Astra low review: Wave 8.22](t3-thread://v2/c492d585-cf0e-426d-b888-e45cbd33a011/thread:delegated-task:command%3Amcp%3A2f296705-30ba-488c-a954-10bb94f44071%3Adelegate-task%3A01205e28-6325-4b62-8a48-68807182fe1c) (`gpt-6.3-astra`, `low`, read-only) — **0 P0, 1 P1, 1 P2**. Both resolved prior to running `benchmarks/runs/w822/`:
  1. **P1:** shared `EXACT_TOL_NM = 1_000.0` from `geometry/connectivity/partition.rs` in `local_cut.rs` (replacing `1_500.0`).
  2. **P2:** checked explicit `avoid_cells`/`avoid_cols` membership in `pass1.rs::apply_scratch_avoid` instead of combined dynamic stamps.
- Pre-run verification gate passed: `cargo fmt --all -- --check`, `cargo clippy --workspace --all-targets -- -D warnings`, **399 Rust tests**, **62 script tests**, **72 benchmark tests**, and `cargo build --release -p router-cli`.

## Serial 7-run evaluation (`benchmarks/runs/w822/` vs `w821/`)

Single-pass release runs with `--router-bin target/release/kicad-router --allow-drc-fail`.

| Run | Unconn (`w821 → w822`) | Thermal | Geom | Ovlp | Vias | Wire mm | Route ms (`w821 → w822`) | CP |
|---|---:|---:|---:|---:|---:|---:|---|---:|
| `port_er` | `3 → 3` | `4 → 4` | `0 → 0` | 0 | `459 → 459` | `2311.211 → 2311.211` | `23077.1 → 26658.6` | False |
| `fixed_er` | `6 → 6` | `5 → 5` | `0 → 0` | 0 | `447 → 447` | `2131.773 → 2131.773` | `30952.0 → 30916.9` | False |
| `ddr5_er` | **`10 → 11`** | `0 → 0` | `0 → 0` | 0 | `285 → 285` | `934.594 → 921.124` | `25587.3 → 27476.1` | False |
| `ddr5_wo_er` | **`7 → 8`** | `0 → 0` | `0 → 0` | 0 | `286 → 285` | `988.671 → 962.615` | `30130.8 → 32289.7` | False |
| `olimex_er` | `28 → 28` | `14 → 14` | `8 → 8` | 0 | `382 → 382` | `2576.135 → 2576.135` | `41629.3 → 42618.2` | False |
| `bp5_er` | `21 → 21` | `0 → 0` | `10 → 10` | 0 | `713 → 713` | `3208.648 → 3208.648` | `50385.0 → 57601.8` | False |
| `face_er` | `0 → 0` | `0 → 0` | `0 → 0` | 0 | `160 → 160` | `453.729 → 453.729` | `545.5 → 544.7` | True |

## Findings and decision

- Both DDR5 runs **regressed by +1 open**: `DQ3` lost `evicted=[DQ2] swap_order connected` and fell back to `r_search+main:r_search`. `DQ2` has 2 pads, `29` segments, and `5` vias, so `local_mutable_cut` partially cut it instead of whole-branch evicting it, freezing the rest of its corridor and blocking `swap_order`.
- Zero new connections were gained on any of the 7 runs while wall-clock overhead rose on `port_er`, `ddr5_er`, `ddr5_wo_er`, `olimex_er`, and `bp5_er`. `b_cap` fell to `0`, yet dense `> 6`-pad nets on `olimex_er` hit `b_splits=2` (`/GPIO25`, `/RD-`, `Net-(ACT1-A)`), and planar crossovers (`AMUX_S3`/`AMUX_S2`) and tight cages (`/USB_PG_N`, `/GPIO21`) remained unsolvable.
- **Decision:** **Rejected and cleanly reverted to `5050c4a`.** Keep `--p6-escape-repair` opt-in; **S+ remains open**. Next (**Wave 8.23**): eliminate small-SMD via-in-pad leaks via opt-in `--p6-strict-smd-relocate`.
