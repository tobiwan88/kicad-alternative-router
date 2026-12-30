# Wave 8.20 — Unlocking `--p6-escape-repair` via `ForbidSmd`, Voronoi Keep-Away Swap-Order, and Main-Grid Fallback

## Root-cause diagnosis

1. **Stage A diagnostic probe (`benchmarks/runs/w820_probe/`, bit-exact parity with `w819/` across all 6 runs, 52 targets):**
   - Aggregated counts: `t_search=98`, `b_cap=50`, `budget=23`, `r_search=17` (zero `val`, `plane`, `ports`, `grid`, `part`, `b_empty`, `b_width`, `r_pair`, or `r_steps` errors).
   - 20/52 targets were starved by `MAX_TOTAL_TRIALS = 24`; 50 blocker trials exceeded `window_opt`'s `24/8` branch cap; `ForbidOwnPad` / `exclude_pad_vias` banned legal off-pad tangent vias (`vd = 60–230 µm`).
   - Fixing those 4 knobs (`w820_v2/`) dropped `budget: 23 -> 0` and `b_cap: 50 -> 6`, while raising `r_search: 17 -> 59` (59/215 trials routed the target cleanly and failed only in `reconnect_evicted`).
2. **Stage C1 2×2 truth-table probe (`benchmarks/runs/w820_diag/`, 3 boards, 20 sampled `r_search` failures):**
   - `(sroi=1, smain=1, tmain=0)`: **12/20 (60%)** — target-first stole the blocker's escape corridor.
   - `(sroi=0, smain=0, tmain=0)`: **4/20 (20%)** — blocker unroutable even without target (`DQ7`, `BUFDIR6`, `BUFDIR7`, `QSPI_SD2`).
   - `(sroi=1, smain=1, tmain=1)`: **2/20 (10%)** — immediately solvable via `search_main_grid(..., fast=false)` (`DQ1`, `Net-(U501-QA)`).
   - `(sroi=1, smain=0, tmain=0)`: **2/20 (10%)** — fine-ROI-only blocker corridor stolen by target (`DQ3`, `BUFIO1`).

## Code changes and LOC

Kept `--p6-escape-repair` opt-in (`default = false`) and preserved existing `window_opt` (`24/8`) and `search_local_roi` (`OwnPad`) behavior verbatim. Every new/refactored escape-repair production module is `<= 200` LOC (all files `< 500` LOC):

| File | LOC | Summary |
|---|---:|---|
| `crates/router-cpu/src/pipeline/retry/escape_diag.rs` | 124 | `TargetDiag`, `roi_err_tag`, `avoid_zones_for_pads`, `record_recovered`, `closest_same_group_pair` |
| `crates/router-cpu/src/pipeline/retry/escape_step.rs` | 174 | `Step`, `try_direct_pair`, `commit_step`, `try_pitches`, `try_main_grid`, `route_pair_step` (with Astra P2 #3 `+main:<reason>` error propagation) |
| `crates/router-cpu/src/pipeline/retry/escape_tx.rs` | 152 | `EvictedNet`, `PadViaPolicy::ForbidSmd`, `ESCAPE_MAX_SEGS=64`/`ESCAPE_MAX_VIAS=16`, `add_validated`, `collect_evicted`, `reconnect_evicted` |
| `crates/router-cpu/src/pipeline/retry/escape_repair.rs` | 197 | 3-phase `try_joint_trial` (Target-First → `avoid_b` → `swap_order`) with `DrcTxn::savepoint`/`rollback_to`, `MAX_TOTAL_TRIALS=64`, fair `per_target` (`6` if `<=8` else `4`) |
| `crates/router-cpu/src/pipeline/retry/cage.rs` | 184 | `collect_targets` + `build_blocker_trials` (up to 3 singles, 1 cross-endpoint pair, up to 2 same-endpoint pairs) |
| `crates/router-cpu/src/pipeline/retry/mask.rs` | 175 | `exclude_smd_pad_vias` (matching `is_via_in_smd_pad`) + Voronoi-clipped `apply_avoid_zones` + 2 unit tests |
| `crates/router-cpu/src/pipeline/retry/route.rs` | 312 | `ViaMask::{None, OwnPad, SmdPad}`, `avoid: &[AvoidZone]`, `search_main_grid` (`steiner_round = 2`) |
| `crates/router-cpu/src/pipeline/retry/mod.rs` | 199 | Registers `escape_diag`, `escape_step`, `escape_repair_v2_tests`, sets `main: None` in `Retry::local_ctx` |
| `crates/router-cpu/src/pipeline/verify/planes.rs` | 184 | Passes `main: Some((args.grid, args.tap_ports))` into `escape_repair` |
| `crates/router-cpu/src/plane/reconnect.rs` | 188 | Passes `main: None` |
| `crates/router-cpu/src/window_opt/net_evict/branch.rs` | 177 | Extracted `connected_mutable_branch_capped`; `connected_mutable_branch` remains capped at `24/8` |
| `crates/router-cpu/src/window_opt/net_evict/mod.rs` | 183 | Re-exports `connected_mutable_branch_capped` |
| `crates/router-cpu/src/window_opt/mod.rs` | 320 | Re-exports `connected_mutable_branch_capped` (+ `#[cfg(test)]` `connected_mutable_branch`, `MAX_BRANCH_SEGS`) |
| `crates/router-cpu/src/pipeline/retry/escape_repair_tests.rs` | 258 | Updated assertions for diagnostic tags and `main: None` |
| `crates/router-cpu/src/pipeline/retry/escape_repair_v2_tests.rs` | 383 | 5 regression tests: `ForbidSmd` tangent vs pad hit, `>24`-seg blocker eviction, cross-endpoint pair eviction + rollback, corridor keep-away + 10-target real eviction budget, and `main_grid` fallback `ForbidSmd`/rollback |

## Review and verification gate

- **Astra low review:** [Astra low review: Wave 8.20](t3-thread://v2/c492d585-cf0e-426d-b888-e45cbd33a011/thread:delegated-task:command%3Amcp%3A628a6449-af6d-4439-b174-31e9c59ecf6f%3Adelegate-task%3Aa07a4017-b97a-44b0-88d5-6946bb1f5048) (`gpt-6.3-astra`, `low`, read-only against `b840184`) — **Approve with P2 follow-ups (0 P0, 0 P1, 3 P2)**. All 3 P2s resolved before commit:
  1. Added `main_grid_fallback_enforces_smd_policy_and_rolls_back` in `escape_repair_v2_tests.rs` covering both `allow_via_in_pad` settings (`t_grid+main:t_val:pad_overlap` + atomic rollback vs accepted `Ok`).
  2. Strengthened the 10-target fair-budget fixture with 10 lane-isolated movable blockers and asserted every target ran eviction trials (no `trials=0`, `no_blockers`, or `budget=1`).
  3. Updated `escape_step.rs::route_pair_step` to append `+main:<reason>` when main-grid fallback also fails.

```sh
cargo fmt --all -- --check                              # pass
cargo clippy --workspace --all-targets -- -D warnings   # pass
cargo test --workspace                                  # 389 passed, 0 failed (270 in router-cpu)
python3 -m unittest discover -s scripts                 # 62 passed
python3 -m unittest discover -s benchmarks              # 72 passed
cargo build --release -p router-cli                     # pass
```

## Serial multi-board A/B evaluation (`benchmarks/runs/w820_v3/`)

Single-pass release runs using `--router-bin target/release/kicad-router --allow-drc-fail` and KiCad refill/DRC (no formal speedup claim).

| Run | Baseline | Arm | Unconn | Thermal | Geom | Ovlp | Vias | Wire mm | Route ms (Δ) | CP | `escape_repairs` connected |
|---|---|---|---:|---:|---:|---:|---:|---:|---|---:|---|
| `crabby_1s` `port_er` | `w818/port_w817` | `split_plane_8` | `3→3` | `4→4` | `0→0` | 0 | `459→459` | `2311.211→2311.211` | `20645.7→25525.5` (`+4879.9`) | False | `0/2` |
| `crabby_1s` `fixed_er` | `w818/fixed_base` | `split_plane_6` | `6→6` | `5→5` | `0→0` | 0 | `447→447` | `2131.773→2131.773` | `24764.3→34446.5` (`+9682.3`) | False | `0/5` |
| `antmicro_ddr5_testbed` `ddr5_er` | `w818/ddr5_base` | `split_m1_fast` | **`12→10`** | `0→0` | `0→0` | 0 | `280→285` | `899.523→934.594` | `14155.4→27802.9` (`+13647.5`) | False | `2/9` (`DQ1`, `DQ3` `swap_order`) |
| `antmicro_ddr5_testbed` `ddr5_wo_er` | `w820_v3/ddr5_sp6_base` | `split_plane_6` | **`11→7`** | `0→0` | `0→0` | 0 | `282→286` | `912.340→988.671` | `12814.4→32685.1` (`+19870.7`)* | False | `4/8` (`CS_N` direct, `DQ3`/`OTD_CA_A`/`TDQS_N` `swap_order`) |
| `olimex_esp32_poe_m2` `olimex_er` | `w818/olimex_base` | `split_plane_8` | `28→28` | `14→14` | `8→8` | 0 | `382→382` | `2576.135→2576.135` | `26424.8→47056.1` (`+20631.3`) | False | `0/13` |
| `buspirate5_rev10a` `bp5_er` | `w819/bp5_base` | `m1_low_via` | `21→21` | `0→0` | `10→10` | 0 | `713→713` | `3208.648→3208.648` | `33315.7→55096.5` (`+21780.8`) | False | `0/16` |
| `crabby_face` `face_er` | `w818/face_base` | `split_m1_fast` | `0→0` | `0→0` | `0→0` | 0 | `160→160` | `453.729→453.729` | `540.4→552.5` (`+12.1`) | True | `0/0` (`{}`) |

\* `ddr5_wo_er` ran a 4-arm portfolio (winner switched from `metal_assisted_dogbone` at `10` opens to `split_plane_6` at `7` opens); `ddr5_sp6_base` is the matched 1-arm `split_plane_6` control without `--p6-escape-repair`.

### KiCad audits (`copper_inventory.py`, pad partition, thermal identity, small-SMD via-in-pad)

- `port_er`, `fixed_er`, `olimex_er`, `bp5_er`, `face_er`: `changes=0, locks={}, th+=0, lost=[], gained=[]`, unchanged `vip` (`0/1/1/3/0`).
- `ddr5_er` (`split_m1_fast`): `changed_nets=4 ['CA7', 'DQ1', 'DQ2', 'DQ3']`, `locks={}`, `vip=1->1 (added=[])`, `th+=0 th-=0`, `lost=[]`, `gained=['DQ1', 'DQ3']`.
- `ddr5_sp6_base -> ddr5_wo_er` (`split_plane_6`): `changed_nets=9 ['CA12', 'CS_N', 'DQ2', 'DQ3', 'LBDQS', 'MIR', 'OTD_CA_A', 'TDQS_N', 'TEN']`, `locks={}`, `vip=1->1 (added=[])`, `lost=[]`, `gained=['CS_N', 'DQ3', 'OTD_CA_A', 'TDQS_N']`.
- 6 real plane/thermal regressions caught and rolled back atomically by `PlaneGuard`: `/RR_C` (`islands /GND 285->289`, `thermal /GND R55.2 zone=20`), `/GPIO23\MDC(RMII)` (`partition +3.3V`), `BUFDIR0` (`thermal GND SW101.2 zone=11`), `Net-(U501-QA)` (`islands GND 547->548`, `547->549`).
- Final post-P2 parity check (`benchmarks/runs/w820_final/ddr5_er.json`): exact match `unconn=10`, `vias=285`, `wl=934.594mm`, `geom=0`, `ovlp=0`, `DQ1` + `DQ3` connected, with `+main:` tags populated on remaining failures.

## Verdict

Wave 8.20 unlocks `--p6-escape-repair` on real dense BGA hardware (`antmicro_ddr5_testbed`: `12 → 10` on `split_m1_fast` and `11 → 7` on matched `split_plane_6`, 4/6 wins from Voronoi keep-away `swap_order`), with zero regressions across 6 boards and full Astra low approval (`0 P0, 0 P1, 3 P2` all resolved). Keep `--p6-escape-repair` **opt-in** (`default = false`); **S+ remains open**. Next: investigate why `crabby_1s` (`/R_Y`, `/USB_PG_N`), `olimex`, and `bp5` still hit `r_search`/`t_search` (`+main:` diagnostics now visible), and reduce `escape_repair` wall-clock overhead on open-heavy boards.
