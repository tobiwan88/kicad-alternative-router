# Wave 8.19 — bounded transactional joint local escape repair (`--p6-escape-repair`)

## Code changes and LOC

Added opt-in, strictly deterministic (zero wall-clock deadlines), board-agnostic joint local escape repair (`--p6-escape-repair`, default `false`), reusing Wave 8.18's `post/via_guard.rs`, `window_opt/net_evict/branch.rs`, `plane/reconnect_task.rs`, `pipeline/retry/route.rs`, and `PlaneGuard`. All touched/new `.rs` files are strictly `< 500` LOC:

| File | LOC | Summary |
|---|---:|---|
| `crates/router-cpu/src/phase6.rs` | 286 | Added `escape_repair: bool` (`false` in `Default` and `off()`) and `escape_repairs: BTreeMap<String, String>` (omitted when empty) |
| `crates/router-cli/src/phase6_args/mod.rs` | 313 | Added `--p6-escape-repair` (`conflicts_with = "off"`) |
| `crates/router-cpu/src/window_opt/net_evict/branch.rs` | 159 | Exposed `connected_mutable_branch`, `MAX_BRANCH_SEGS`, `MAX_BRANCH_VIAS` as `pub(crate)` (re-exported via `net_evict/mod.rs` and `window_opt/mod.rs`) |
| `crates/router-cpu/src/plane/reconnect_task.rs` | 105 | Exposed `ordered_open_pairs` and `make_task` (re-exported as `make_pair_task` in `plane/mod.rs`); Astra low P2 #2: bounded `BinaryHeap` streaming selection (`O(limit)` memory, `limit == 0` early return) + unit test |
| `crates/router-cpu/src/pipeline/retry/route.rs` | 238 | Added `search_local_roi_fast` sharing `search_local_roi_inner` via `RoiQuery` and `LocalRouteOut` (no `too_many_arguments` / `type_complexity` warnings) |
| `crates/router-cpu/src/pipeline/retry/cage.rs` | 131 | `collect_cage_blockers` (`ESCAPE_RADIUS_NM = 1_250_000`, `MAX_BLOCKER_PADS = 6`, layer-mask shift guard, excludes planes/protected/override nets) and `build_blocker_trials` (up to 4 singles + 2 same-endpoint pairs) |
| `crates/router-cpu/src/pipeline/retry/escape_tx.rs` | 209 | `add_validated` (`ForbidOwnPad` when `!allow_via_in_pad`, `is_through_via_def`, Astra low P2 #1 `seg_matches` overlap dedup), `collect_evicted`, `reconnect_evicted` (uses `DrcTxn::savepoint`/`rollback_to`), `record_recovered` |
| `crates/router-cpu/src/pipeline/retry/escape_repair.rs` | 204 | `run_escape_repair`: deterministic budgets (`MAX_TARGETS = 16`, `MAX_TOTAL_TRIALS = 24`, `MAX_RECONNECT_STEPS = 4`, `PITCHES = [75_000, 100_000, 125_000]`), lazy `PlaneGuard` invalidated on every commit, `DrcTxn::savepoint`/`rollback_to` |
| `crates/router-cpu/src/pipeline/retry/escape_repair_tests.rs` | 250 | 6 regression tests: single eviction, protected/plane blocker, unroutable blocker atomic rollback, plane-split atomic rollback, pair eviction, and `add_validated` same-net overlap dedup |
| `crates/router-cpu/src/pipeline/verify/planes.rs` | 183 | Wires `run_escape_repair` right after `retry_unrouted` when `cfg.phase6.escape_repair` is true |

### Bugs caught and fixed before commit

1. **Rollback atomicity bug (caught by Helium's `escape_repair_tests.rs`):** `escape_repair.rs` and `escape_tx.rs` initially opened nested `DrcTxn::begin(tx.query())` calls and called `.commit()`, which cleared the inner undo log without merging into the outer `tx`, leaking target/detour copper on failed `reconnect_evicted` or `PlaneGuard` checks. Fixed by using `tx.savepoint()` / `tx.rollback_to(sp)` directly on the outer `DrcTxn`; workspace-wide grep confirmed zero other nested `DrcTxn::begin` sites.
2. **Astra low review:** [Astra low review: Wave 8.19](t3-thread://v2/c492d585-cf0e-426d-b888-e45cbd33a011/thread:delegated-task:command%3Amcp%3A31c76d9a-eed8-48ef-8887-7e15ef324835%3Adelegate-task%3A2ea52c1b-b8e4-4942-a518-62be73175cee) (`gpt-6.3-astra`, `low`, read-only against `5ee1211`) returned **0 P0, 0 P1, 2 P2**:
   - **P2 #1 resolved:** `escape_tx.rs::add_validated` now skips adding candidate segments matching existing same-net segments via `pipeline::ripup::seg_matches`; covered by `add_validated_skips_overlapping_same_net_segment`.
   - **P2 #2 resolved:** `plane/reconnect_task.rs::ordered_open_pairs` now streams through a bounded `BinaryHeap` of size `<= limit` (`O(limit)` memory, `limit == 0` early exit); covered by `ordered_open_pairs_streams_closest_pairs`.

## Verification gate

```sh
cargo fmt --all -- --check          # pass
cargo clippy --workspace --all-targets -- -D warnings  # pass
cargo test --workspace              # 382 passed, 0 failed (263 in router-cpu)
python3 -m unittest discover -s scripts     # 62 passed
python3 -m unittest discover -s benchmarks  # 72 passed
cargo build --release -p router-cli # pass
```

## Serial multi-board A/B evaluation (`benchmarks/runs/w819/`)

Single-pass release runs with `--allow-drc-fail` and KiCad refill/DRC — no formal speed claim. `--p6-escape-repair` remains **opt-in** (`default = false`).

| Board / Run | Baseline | Arm | Unconn | Thermal | Geom | Ovlp | Vias | Wire mm | Route ms (Δ vs base) | CP | `escape_repairs` |
|---|---|---|---:|---:|---:|---:|---:|---:|---|---:|---|
| `crabby_1s` `port_er` | `w818/port_w817` | `split_plane_8` | 3 | 4 | 0 | 0 | 459 | 2311.211 | 21021.3 (`+375.7`) | False | 2 `evict_failed` (`/R_Y`, `/USB_PG_N`) |
| `crabby_1s` `port_er_contacted` | `w818/port_w817` | `split_plane_8` | 3 | 4 | 0 | 0 | 459 | 2311.211 | 21843.2 (`+1197.6`) | False | 2 `evict_failed` (`/R_Y`, `/USB_PG_N`) |
| `crabby_1s` `fixed_er` | `w818/fixed_base` | `split_plane_6` | 6 | 5 | 0 | 0 | 447 | 2131.773 | 26035.4 (`+1271.1`) | False | 5 `evict_failed` |
| `antmicro_ddr5_testbed` `ddr5_er` | `w818/ddr5_base` | `split_m1_fast` | 12 | 0 | 0 | 0 | 280 | 899.523 | 15892.5 (`+1737.1`) | False | 9 `evict_failed` |
| `antmicro_ddr5_testbed` `ddr5_wo_er` | `w819_probe/ddr5_wo` | `metal_assisted_dogbone` | 10 | 0 | 0 | 0 | 283 | 963.366 | 18782.2 (`+3249.2`) | False | 7 `evict_failed` |
| `olimex_esp32_poe_m2` `olimex_er` | `w818/olimex_base` | `split_plane_8` | 28 | 14 | 8 | 0 | 382 | 2576.135 | 30076.8 (`+3652.0`) | False | 13 `evict_failed` |
| `crabby_face` `face_er` | `w818/face_base` | `split_m1_fast` | 0 | 0 | 0 | 0 | 160 | 453.729 | 563.1 (`+22.7`) | True | `{}` (empty) |
| `buspirate5_rev10a` `bp5_base` | — | `m1_low_via` | 21 | 0 | 10 | 0 | 713 | 3208.648 | 33315.7 | False | — |
| `buspirate5_rev10a` `bp5_er` | `w819/bp5_base` | `m1_low_via` | 21 | 0 | 10 | 0 | 713 | 3208.648 | 34367.7 (`+1052.0`) | False | 16 `evict_failed` |

### Audits

- `scripts/copper_inventory.py` across all 8 A/B pairs: **`changes=0, locks={}`** (bit-exact parity; zero lost pad groups, zero new thermal/DRC errors, zero drill overlaps, zero new via-in-pad).
- KiCad small-SMD via-in-pad check (`HitTest(vp, min(vr, 50_000))`) on `w819`: `port_er=0`, `face_er=0`, `fixed_er=1`, `ddr5_er=1`, `olimex_er=1`, `bp5_er=3` (all pre-existing in baseline copper since `changes=0`).

## Verdict

Wave 8.19 delivers a clean, deterministic, rollback-safe (`savepoint`/`rollback_to`), Astra-reviewed `--p6-escape-repair` framework with modest overhead (`+0.02s` to `+3.65s`) and zero regressions across 6 boards, while **S+ remains open**. All 52 real-board target attempts found eligible blockers (zero `no_blockers`) yet ended in `evict_failed` without diagnostic breakdown. Next: **Wave 8.20** — instrument per-stage `escape_repair` failure counters (`branch_cap`, `target_no_path`, `target_validate`, `blocker_reconnect`, `plane_guard`) to isolate and fix the dominant real-board rejection cause.
