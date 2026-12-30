# Wave 8.13 — contacted-copper plane guard

## Fragment audit and KiCad replay

In `benchmarks/runs/w813/usb.json` (default `GuardMode::AllFragments`), the 75 µm early `/USB_PG_N` candidate (7 segments, 2 vias) was rejected solely by `islands /GND 17->19`. The snapshot (`crates/router-cpu/src/plane/trial.rs`) showed both additional `/GND` fragments carried zero pads, zero vias, and zero tracks:

- `B.Cu`, `0.6844 mm²`, `group 16` (still overlapping the companion `B.Cu` pour in `copper_groups`).
- `F.Cu`, `0.5555 mm²`, `group 10`.

Replaying that exact geometry onto a disposable copy of `benchmarks/local_boards/crabby_1s/unrouted.kicad_pcb` with KiCad refill (`benchmarks/runs/w813/replay/audit.json`) confirmed:

- `unconnected_count`: `216 -> 215` (`gained: ["/USB_PG_N"]`, `lost: []`)
- `starved_thermal_count`: `8 -> 8` (`thermal_added: []`, `thermal_removed: []`)
- `geometric_drc_errors`: `0`, `overlapping_drills`: `0`, `changed_zones`: `[]`

## Opt-in contacted-copper guard

Added `GuardMode::ContactedCopper` behind opt-in `--p6-plane-contacted-only` (default `false`, `GuardMode::AllFragments` unchanged). It is wired through `Phase6Config`, `WindowOptConfig`/`WindowCtx`, `pipeline/retry`, `window_opt/net_evict`, and `plane::{bridge,anchor,relief}`.

Both modes keep `starved_sites` and `NetPartition::of_with_islands` checks intact. In `ContactedCopper` mode, raw `map.len() > before.islands` is replaced by:

1. Non-increasing count of `copper_groups` roots touched by any pad contact, same-net via, or same-net segment (`contacted`).
2. Per-cluster preservation for every surviving pre-existing same-net via and segment slot: it must stay on a pour (`copper_lost`), remain in the same `copper_groups` root as its pre-existing cluster peers (`copper_group`), and keep every originally co-clustered pad in that root (`copper_pad`).

`crates/router-cpu/src/plane/tests/guard.rs` covers empty fragments, overlapping companion pours, separating a same-net via from pads, losing pour contact completely, isolating one spoke of a four-spoke pad below the starvation threshold, and simultaneous merge + split leaving the net contacted-group count unchanged (testing both `copper_pad` and `copper_group`).

## Serial diagnostic runs on `crabby_1s`

All runs used `--trace-thermals` and fresh stems under `benchmarks/runs/w813/`, audited with KiCad refill against `w87/portfolio` or `w87/fixed` (pad UUID partitions, locked copper, thermal UUIDs, and per-zone/layer outline and isolated-island counts). No speed claims are made from traced runs.

| Run | Opens | Thermal errors | Geom errors | Drill overlaps | Vias | Wire mm | Changed nets vs base |
|---|---:|---:|---:|---:|---:|---:|---:|
| `w87/portfolio` (baseline) | 3 | 4 | 0 | 0 | 463 | 2311.211 | — |
| `usb_contacted` (portfolio + `--p6-plane-contacted-only` + `--p6-early-net=/USB_PG_N`) | 4 | 7 | 0 | 0 | 452 | 2250.466 | 23 |
| `port_contacted` (portfolio + `--p6-plane-contacted-only`) | 3 | 4 | 0 | 0 | 463 | 2311.211 | 0 |
| `w87/fixed` (`split_plane_6` baseline) | 6 | 5 | 0 | 0 | 451 | 2131.773 | — |
| `fixed_contacted` (`split_plane_6` + `--p6-plane-contacted-only`) | 6 | 5 | 0 | 0 | 451 | 2131.773 | 0 |

### Findings

- **`usb_contacted` regressed.** `ContactedCopper` allowed `/USB_PG_N` to seed (`early_result: 75000 ports=16/16 seeded`, `0.000 -> 19.025 mm`, `0 -> 2` vias) and `/VBAT_IN` also closed, but later routing dropped `/CHG_GATE` (`4.889 -> 0.000 mm`, `2 -> 0` vias), `/CHG_OUT`, and `/VBAT` (`3 -> 4` opens). KiCad reported three new `isolated` thermal errors on `J4.1` (`/CELL_NEG`, pad UUID `129fff69-1249-418e-bf91-9a755067b14e`) across `F.Cu`, `In2.Cu`, and `In3.Cu` (`static=3 -> routed=1` in Rust, `4 -> 7` total thermal errors). Locks were unchanged. Across 23 changed nets, `/USB_N` moved from `43.614 mm` / `5` vias to `38.023 mm` / `8` vias and `/USB_P` from `31.697 mm` / `4` vias to `30.617 mm` / `4` vias. Nine zone outline counts changed (including `/CELL_NEG` `In2.Cu`/`In3.Cu` `1->2`, `/VBAT/In2.Cu` `1->2`, `/VBAT_SW/F.Cu` `2->3`, and `/GND` pours decreasing), all with `isolated=0`.
- **`port_contacted` and `fixed_contacted` were identical to their Wave 8.7 controls.** Both had `0` changed nets, `0` lost/gained pad groups, `0` lock changes, `0` thermal diffs, and `0` zone diffs. In `unrouted_retries`, the fixed-copper 75 µm probes now passed `ContactedCopper` for `/USB_PG_N` (`U4.7`, `U1.7`) on the portfolio and for `/R_P` (`R22.1`, `U2.22`) on `split_plane_6`, while `/CHG_GATE` still hit `contacted /GND 7->8` on fixed copper in both runs.
- Neither `port_contacted` nor `fixed_contacted` accepted a thermal bridge, relief detour, or anchor (`thermal_bridges=0`, `thermal_anchors=0`, `relief_detours=0`).

## Verdict and verification

Keep `--p6-plane-contacted-only` and `--p6-early-net` experimental and off by default. `ContactedCopper` accurately separates uncontacted fill fragments from real contacted-copper regressions in unit tests and fixed-copper probes, but early whole-net seeding of `/USB_PG_N` still cascades into worse opens (`3 -> 4`) and new `/CELL_NEG` thermal errors (`4 -> 7`). The next step should avoid unilateral early seeding and instead investigate local escape reservation or post-route repair for the contested `/USB_PG_N` / `/CHG_GATE` / `/R_Y` exits without displacing `/CELL_NEG` spokes.

Checks: `cargo fmt --all -- --check`, `cargo clippy --workspace --all-targets -- -D warnings`, `cargo test --workspace` (`345` passed, `0` failed), `scripts` Python tests (`62` passed), `benchmarks` Python tests (`72` passed), release `kicad-router` build. All modified Rust files remain under 500 lines.
