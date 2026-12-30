# Wave 8.23 — Opt-in Strict Small-SMD Via-in-Pad Relocation

## Changes implemented

Added opt-in `--p6-strict-smd-relocate` (`default = false`, `conflicts_with = "off"`) across `router-cpu` and `router-cli`:
- `crates/router-cpu/src/phase6.rs` and `crates/router-cli/src/phase6_args/mod.rs`: flag wiring with default-off parity (`flags_off_parity` and `default_phase6_parity` remain bit-exact).
- `crates/router-cpu/src/pipeline/retry/mask.rs`: shared `for_each_smd_pad_col`, exported `exclude_smd_pad_vias`, and added `stamp_smd_pad_vias_dyn`.
- `crates/router-cpu/src/post/relocate_strict/{mod.rs,search.rs,tests.rs,tests_guards.rs,tests_plane.rs}`:
  - Transactional per-task `DrcTxn` rollback restoring exact segment/via slot IDs for `PlaneGuard`.
  - Shared `mark_smd_dead_access` + direct `route_task_drc_clean_seeded` (preserving `scratch.dead_access` across hard-blocked main-grid and fine-ROI `[75k, 50k]` fallback searches with `exact_stamps=strict_boundary=release_start=true`, `max_cells=300_000`, `Pad` span `<= 12 mm`).
  - Full candidate `&vias` passed to `commit_geometry` so reused vias record `tid` in `via_owners`.
  - Shared mutable vias released on commit (only `< fvc` / `< fsc` fixed IDs re-attached); `relocated` counts physical removals minus new non-coincident SMD vias (`removed_vip.saturating_sub(new_phys_vip)`).
  - `NetPartition` (`ContactMode::Exact`) preservation plus incremental `PlaneGuard` (`plane/guard/mod.rs`, `plane/raster_grid.rs::raster_pitch`, rule-derived per-plane clearance margin in `affected_plane_nets`).
- `crates/router-cpu/src/post/stitch.rs`: `forbid_smd` gate skipping small-SMD stitch vias when enabled.
- `crates/router-cpu/src/geometry/connectivity/rescue.rs`: strict-SMD pass first (seeded with `mark_smd_dead_access` and `stamp_smd_pad_vias_dyn`, `smd_via_pen=1500`) before soft fallback (`smd_via_pen=750`).

## Review record (3 Astra low rounds)

- **Round 1:** [Astra low review: Wave 8.23](t3-thread://v2/c492d585-cf0e-426d-b888-e45cbd33a011/thread:delegated-task:command%3Amcp%3A2f296705-30ba-488c-a954-10bb94f44071%3Adelegate-task%3A623f2d84-5be4-453e-b6c8-e7614d56d074) — 0 P0, 2 P1, 1 P2 (fixed: seeded `dead_access` preservation, full `&vias` to `commit_geometry`, shared-via release + physical counting).
- **Round 2:** [Astra low re-review: Wave 8.23 v2](t3-thread://v2/c492d585-cf0e-426d-b888-e45cbd33a011/thread:delegated-task:command%3Amcp%3A2f296705-30ba-488c-a954-10bb94f44071%3Adelegate-task%3A4f157479-44c4-4593-8320-aca475a3f985) — 0 P0, 2 P1, 1 P2 (fixed: `DrcTxn` per-task rollback, rule-derived per-plane clearance margin, `StrictFixture` removing `clippy::too_many_arguments`).
- **Round 3:** [Astra low final re-review: Wave 8.23 v3](t3-thread://v2/c492d585-cf0e-426d-b888-e45cbd33a011/thread:delegated-task:command%3Amcp%3A2f296705-30ba-488c-a954-10bb94f44071%3Adelegate-task%3A6f752977-d9e5-49c2-83ea-f7f79b60aa41) — **0 P0, 0 P1, 1 P2 (test-only)**; test-only P2 fixed in `tests_plane.rs` with positive control (`with_p1=false -> reloc==1`), guarded rejection (`with_p1=true -> reloc==0`), and exact `Some("copper_lost N1")` assertion.

## Serial 16-run A/B evaluation (`benchmarks/runs/w823_v3/`)

Single-pass release runs with `--router-bin target/release/kicad-router --allow-drc-fail` (holdout `tanksync_rx_11ca70b935` excluded). Small-SMD VIP counts measured with KiCad's exact `p.GetEffectivePolygon(lyr)` distance check (`dist <= min(vd/2, 50 µm)`). All **8/8** pairs achieved exact KiCad DRC `by_type`, `unconn`, `starved_thermal`, `geometric_drc_errors`, and `overlapping_drills == 0` parity.

| Run | VIP (`base → strict`) | Reloc | Unconn | Thermal | Geom | Ovlp | Vias | Wire mm (`base → strict`) | Route ms (`base → strict`) | CP |
|---|---:|---:|---:|---:|---:|---:|---:|---|---|---:|
| `bunny_mainboard` | **`1 → 0`** | `1 → 2` | 0 | 0 | 0 | 0 | `487 → 487` | `3010.010 → 3010.478` | `23897.5 → 24853.5` | True |
| `crabby_face` | `0 → 0` | `1 → 1` | 0 | 0 | 0 | 0 | `160 → 160` | `453.729 → 453.729` | `541.9 → 750.5` | True |
| `crabby_1s (fixed)` | **`1 → 0`** | `2 → 3` | 6 | 5 | 0 | 0 | `447 → 447` | `2131.773 → 2130.765` | `25253.7 → 26945.5` | False |
| `crabby_1s (port)` | `0 → 0` | `2 → 2` | 3 | 4 | 0 | 0 | `459 → 459` | `2311.211 → 2310.151` | `21262.5 → 23050.2` | False |
| `antmicro_ddr5_testbed` | **`1 → 0`** | `0 → 1` | 12 | 0 | 0 | 0 | `280 → 280` | `899.523 → 899.604` | `14389.1 → 15991.7` | False |
| `buspirate5_rev10a` | **`3 → 2`** | `1 → 2` | 21 | 0 | 10 | 0 | `713 → 713` | `3208.648 → 3218.939` | `34296.5 → 36181.8` | False |
| `olimex_esp32_poe_m2` | `1 → 1` | `0 → 0` | 28 | 14 | 8 | 0 | `382 → 382` | `2576.135 → 2576.135` | `28017.2 → 29496.8` | False |
| `cynthion` | **`13 → 14`** | `9 → 8` | 45 | 3 | 11 | 0 | `945 → 946` | `3367.863 → 3367.732` | `53425.0 → 73413.3` | False |

## Findings and decision

- **5/8** runs hit exact **`VIP = 0`** under `--p6-strict-smd-relocate` (`bunny_mainboard` `R_FB5_BOT.2`, `crabby_1s (fixed)` `R47.2`, and `antmicro_ddr5_testbed` `U1.H10` eliminated; `crabby_face` and `crabby_1s (port)` stayed `0`), with `+0.21s..+1.89s` overhead on the first 7 runs.
- `buspirate5_rev10a` dropped `3 → 2` (`RN307.4` and `RN315.8` eliminated; `C501.2` introduced, `U503.10` remains); `olimex_esp32_poe_m2` kept `RM2.4.1` (`+3.3VLAN`) boxed in.
- **`cynthion` regressed honestly (`13 → 14` VIP, `945 → 946` vias, `+19.99s`):** via diff shows `('+1V1', 132988, 93412) → ('+1V1', 133000, 93375)` plus surviving `('+1V1', 131599, 93332)` on `IC1.G9` (`C13.1`, `B.Cu`), which legacy unguarded relocation (`reloc=9`) removed while `relocate_strict` (`reloc=8`, `AllFragments` `PlaneGuard`) rejected; winning-arm `rep_ms` grew `41.80s → 51.15s` (`+9.34s`) and total across `portfolio_2_metal` grew `53.43s → 73.41s` (`+19.99s`) from fine-ROI / `PlaneGuard` work across both portfolio arms.
- **Decision:** Keep `--p6-strict-smd-relocate` **opt-in (default OFF)**. Next (**Wave 8.24**): reduce `cynthion` `try_fine_roi` / `PlaneGuard` cost, evaluate `GuardMode::ContactedCopper` on `C13.1`/`IC1.G9`, and add preventative Phase-B/C SMD via avoidance or local 1-blocker eviction for boxed-in VIPs (`olimex`, `bp5`, `cynthion`). **S+ remains open**.
