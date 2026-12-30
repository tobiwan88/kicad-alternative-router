# Wave 8.18 — shared candidate safety & AGENTS.md cleanup

## Code changes and LOC

Implemented Astra P1 #4, Astra P1 #5, Astra P2 #5, shared candidate-via/copper validation, and `AGENTS.md` cleanup (`pipeline/retry/route.rs` removing `#[allow(clippy::too_many_arguments)]`, plus splitting `post/layer_swap_2l/` and `window_opt/net_evict/` into lean single-responsibility submodules). All Wave 8.18 new/refactored files are strictly `< 500` LOC (and `<= 200` except `post/stitch.rs` at 202, `plane/tests/stitch_guard.rs` at 203, and untouched pre-existing `window_opt/foreign.rs` at 497):

| File | LOC | Summary |
|---|---:|---|
| `crates/router-cpu/src/post/via_guard.rs` | 192 | Shared `PadViaPolicy::{Allow, ForbidSmd, ForbidOwnPad}`, `CandidatePolicy`, `is_through_via_def`, `via_def_covers_span`, `via_spans_layer`, `coincident_same_net_via`, `covered_by_existing_via`, `remaining_via_budget_with`, `remaining_plane_vias`, `validate_new_through_via`, `validate_candidate_copper`, `add_unique_vias` |
| `crates/router-cpu/src/plane/stitch.rs` | 111 | Astra P1 #5: guards `num_layers == 0`, checks `is_through_via_def`, uses `remaining_plane_vias`, and validates via `validate_new_through_via` (no `is_layer_allowed` filter so plane nets keep through stitching) |
| `crates/router-cpu/src/post/stitch.rs` | 202 | `--p6-off` fallback: `is_through_via_def`, `remaining_plane_vias`, `!coincident_same_net_via`, and Astra low P2 fix requiring `via_spans_layer` + `on_inner_plane` in `already_stitched` |
| `crates/router-cpu/src/plane/anchor.rs` | 196 | Reuses `is_through_via_def` and `remaining_plane_vias` |
| `crates/router-cpu/src/plane/anchor_sites.rs` | 84 | Re-exports `via_guard::coincident_same_net_via as coincident` |
| `crates/router-cpu/src/plane/joint.rs` | 200 | Uses `validate_new_through_via` |
| `crates/router-cpu/src/plane/reconnect.rs` | 187 | Uses `validate_candidate_copper` (`ForbidOwnPad` when `!allow_via_in_pad`) + `is_through_via_def` |
| `crates/router-cpu/src/pipeline/retry/route.rs` | 189 | Removed `#[allow(clippy::too_many_arguments)]` via `CommitCandidate`; uses `validate_candidate_copper` + `is_through_via_def` |
| `crates/router-cpu/src/pipeline/retry/shift.rs` | 193 | Adds `via_def_covers_span` check before accepting shifted via |
| `crates/router-cpu/src/pipeline/verify/polish.rs` | 188 | Passes `allow_via_in_pad: args.cfg.allow_via_in_pad` into `Swap2lCtx` |
| `crates/router-cpu/src/post/layer_swap_2l/` | 55–190 each | Split into `branches.rs` (176), `budget.rs` (55), `goals.rs` (110, `type PadPair` alias), `mod.rs` (190), `reconnect.rs` (137), `resynth.rs` (64), `stats.rs` (128), `test_fixtures.rs` (117), `tests.rs` (101), `tests_guard.rs` (168); enforces `validate_swap_copper` with `PadViaPolicy::ForbidSmd` matching `relocate_smd_via_in_pads` and `GuardCtx::ok` |
| `crates/router-cpu/src/window_opt/foreign.rs` | 497 | `GuardCtx::ok` delegates to `validate_candidate_copper` (`PadViaPolicy::ForbidSmd` when `!allow_via_in_pad`, `allow_existing_via_reuse: true`, `count_fixed_vias_in_budget: false`) |
| `crates/router-cpu/src/window_opt/net_evict/` | 90–181 each | Astra P2 #5: extracted `plane_guard.rs` (90) enforcing strict island-aware `NetPartition::of_with_islands` reduction for plane-bearing hot nets; `mod.rs` (181), `reconnect.rs` (169, reuses `via_guard::add_unique_vias`) |
| `crates/router-cpu/src/plane/tests/stitch_guard.rs` | 203 | 7 regression tests covering buried def, coincident fixed blind via, `max_vias` incl. fixed vias, `allow_via_in_pad`, `via_guard` span/coverage/batch/policy checks, and fallback non-covering blind/buried via |
| `crates/router-cpu/src/window_opt/tests/net_evict_plane.rs` | 148 | Unconditional regression verifying polygon `Exact` 2→1 vs `of_with_islands` 2→2 rejects with `net_evict_plane_open`, plus positive control on real copper |

Design note: `post::layer_swap_2l::stats::swap_policy` uses `PadViaPolicy::ForbidSmd` (not `ForbidOwnPad`) when `!allow_via_in_pad` because the existing Test 2 (`swaps_single_fcu_trunk_crossing_two_bcu_jumpers_from_four_vias_to_two`) places net 3's fallback vias at `171.7 µm` from the pad edge (`drill_r = 125 µm`, `is_via_in_smd_pad == false`), where only the outer annular ring grazes the pad.

## Astra low review

- Review thread: [Astra low review: Wave 8.18](t3-thread://v2/c492d585-cf0e-426d-b888-e45cbd33a011/thread:delegated-task:command%3Amcp%3A31c76d9a-eed8-48ef-8887-7e15ef324835%3Adelegate-task%3A990fc588-6f3d-466e-b72b-7bdaa5a43123) (`gpt-6.3-astra`, `low`, read-only against `772a2bf`).
- Verdict: **0 P0, 0 P1, 1 P2**.
- **P2 resolved:** `post/stitch.rs` `already_stitched` skipped nearby same-net vias without verifying span coverage to an inner mate. Fixed via `via_guard::via_spans_layer` and shared `on_inner_plane`, plus regression test `fallback_stitch_ignores_nearby_non_covering_blind_via` (testing both `(0, 0)` blind and `(1, 2)` buried nearby vias).

## Verification gate

```sh
cargo fmt --all -- --check          # pass
cargo clippy --workspace --all-targets -- -D warnings  # pass
cargo test --workspace              # 375 passed, 0 failed (256 in router-cpu)
python3 -m unittest discover -s scripts     # 62 passed
python3 -m unittest discover -s benchmarks  # 72 passed
cargo build --release -p router-cli # pass
```

## Serial multi-board verification (`benchmarks/runs/w818/`)

Single-pass release runs with `--allow-drc-fail` and KiCad refill/DRC — no new formal speedup claim.

| Board / Run | Flags | Arm | Unconn | Thermal | Geom | Ovlp | Vias | Wire mm | Stitch | Elim2L | Risk | Route ms | CP |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `crabby_1s` `port_w817` | `--max-iter 8` + w817 window flags | `split_plane_8` | 3 | 4 | 0 | 0 | 459 | 2311.211 | 15 | 0 | 38 | 20645.65 | False |
| `crabby_1s` `port_base` | default | `split_plane_6` | 6 | 5 | 0 | 0 | 447 | 2131.773 | 22 | 0 | 29 | 27278.51 | False |
| `crabby_1s` `fixed_base` | `--portfolio 1 --policy-arm=split_plane_6` | `split_plane_6` | 6 | 5 | 0 | 0 | 447 | 2131.773 | 22 | 0 | 29 | 24764.27 | False |
| `crabby_face` `face_base` | default | `split_m1_fast` | 0 | 0 | 0 | 0 | 160 | 453.729 | 7 | 0 | 7 | 540.43 | True |
| `crabby_face` `face_swap2l` | `--p6-layer-swap-2l` | `split_m1_fast` | 0 | 0 | 0 | 0 | 160 | 453.729 | 7 | 0 | 7 | 541.09 | True |
| `tanksync_tx` `tanksync_tx_base` | default | `2l_balanced` | 0 | 0 | 0 | 0 | 39 | 2298.127 | 0 | 13 | 1 | 4505.15 | True |
| `tanksync_tx` `tanksync_tx_swap2l` | `--p6-layer-swap-2l` | `2l_balanced` | 0 | 0 | 0 | 0 | 36 | 2301.347 | 0 | 16 | 1 | 22901.72 | True |
| `tanksync_rx` `tanksync_rx_base` | default | `2l_high_repair` | 0 | 0 | 0 | 0 | 14 | 1202.798 | 0 | 9 | 1 | 1681.15 | True |
| `tanksync_rx` `tanksync_rx_swap2l` | `--p6-layer-swap-2l` | `2l_high_repair` | 0 | 1 | 0 | 0 | 12 | 1067.972 | 0 | 11 | 1 | 4536.44 | False |
| `olimex_esp32_poe_m2` `olimex_base` | default | `split_plane_8` | 28 | 14 | 8 | 0 | 382 | 2576.135 | 4 | 0 | 129 | 26424.81 | False |
| `antmicro_ddr5_testbed` `ddr5_base` | default | `split_m1_fast` | 12 | 0 | 0 | 0 | 280 | 899.523 | 0 | 0 | 0 | 14155.40 | False |

### KiCad copper & via-in-pad audits

- `scripts/copper_inventory.py` (`w817 -> w818`) across all 6 matched default pairs (`port`, `fixed`, `face`, `tanksync_rx`, `olimex`, `ddr5`): **`changes=0, locks={}`** on every board (bit-exact parity).
- KiCad `pcbnew` small-SMD via-in-pad audit (`HitTest(vp, 0)` and `HitTest(vp, min(vr, 50_000))`) across `face_base`, `face_swap2l`, `tanksync_tx_base`, `tanksync_tx_swap2l`, `tanksync_rx_base`, and `tanksync_rx_swap2l`: **`center=0, within50um=0`** on all 6 boards.
- Note on opt-in `--p6-layer-swap-2l`: on `tanksync_tx`, it passed `CP=True` and reduced vias `39 -> 36`; on `tanksync_rx`, it reduced vias `14 -> 12` (`wl 1202.798 -> 1067.972 mm`) with `0` geometric DRC and `0` via-in-pad, but introduced 1 `starved_thermal` (`J4.2 GND` on `B.Cu`, `1/2` spokes). Keep `--p6-layer-swap-2l` opt-in.

## Verdict

Wave 8.18 consolidates candidate-via/copper safety behind `post/via_guard.rs`, closes Astra P1 #4, P1 #5, P2 #5, and the Astra low P2 in `post/stitch.rs`, and brings all Wave 8.18 modules cleanly under `AGENTS.md` limits with bit-exact parity across all 6 matched default boards. **S+ remains open.** Next: **Wave 8.19** (joint local escape repair for contested endpoints / multi-board open reduction).
