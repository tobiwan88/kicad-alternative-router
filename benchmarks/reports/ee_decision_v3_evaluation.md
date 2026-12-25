# Experienced-EE Routing Decision Report — v3 S+ Tier (`ours_v3_splus`)

- **Schema:** `routing_decision.v1` ([routing_decision_api.py](/Users/tobi/.t3/projects/kicad-alternative-router/scripts/routing_decision_api.py))
- **Raw Data:** [ee_decision_v3_results.json](/Users/tobi/.t3/projects/kicad-alternative-router/benchmarks/reports/ee_decision_v3_results.json)
- **Visual Dashboard:** [ee_decision_v3_comparison.html](/Users/tobi/.t3/projects/kicad-alternative-router/benchmarks/reports/ee_decision_v3_comparison.html)
- **License:** Clean-room `MIT OR Apache-2.0` (0 GPL-3.0 code)

## 1. Executive Summary (0–10 Senior-EE Scale)

| Variant | Boards | Avg Overall | Q1 DRC/Comp (25%) | Q2 Return/Planes (20%) | Q3 Via Disc. (15%) | Q4 Topo/3W (15%) | Q5 DFM (15%) | Q6 Power/Agil. (10%) | Total Wall-Clock |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `freerouting_v2_6` | 4 | **6.20** | 3.12 | 4.61 | 9.90 | 9.37 | 8.11 | 3.90 | `250.61 s` (1.0×) |
| `ours_v2` (Post-MVP) | 4 | **8.01** | 9.06 | 8.42 | 5.45 | 9.22 | 7.18 | 7.88 | `17.34 s` (14.5×) |
| **`ours_v3_splus`** | **4** | **8.44** (**+0.43**) | **9.35** | **7.95** | **8.04** (**+2.59**) | **9.20** | **7.61** (**+0.43**) | **7.88** | **`16.71 s` (15.0×)** |
| `orig_existing` (Human) | 3 | **8.65** | 10.00 | 9.03 | 7.75 | 9.34 | 6.12 | 8.67 | n/a |

**Key Outcomes:**
- **4/4 `ADOPT_NEW`** against `ours_v2` (every single board improved: `+0.25`, `+0.21`, `+0.77`, `+0.50`).
- **4/4 `ADOPT_NEW`** against `freerouting_v2_6` (up from 3/4 in v2; avg **`+2.24`** points higher at **`15.0×` speedup**).
- **Via-in-SMD-Pad collapsed `304 → 18` (-94.1%)** across all 4 boards; `Q3 Via Discipline` (`8.04`) now beats the human `orig_existing` baseline (`7.75`).
- **Hard DRC errors dropped `3 → 1`** across all 4 boards (**`0` geometric DRC**, **`0` overlapping drills**); 6-layer `crabby_1s` achieved **`0` DRC errors** (down from `3`).
- **Total unconnected airwires dropped `6 → 5`** (vs Freerouting `82`), and total wall-clock improved `17.34 s → 16.71 s`.
- **`--export-dru` verified against KiCad 10 `kicad-cli pcb drc`** on `tier2_highspeed`: `0` syntax errors, `0` DRC errors, `0` unconnected (`CleanPass=True`, `Z=3`, `diff=1/1`, `lm=2/2`).
- **Workspace & Skill Verification:** `cargo test --workspace` **48/48 PASS**; `install_macos.sh --rebuild` exit `0`; `route.py --selftest` PASS on both repo and synced skill copies.

## 2. Per-Board Decision Breakdown (`v2 → v3 S+`)

| Board | FR v2.6 | Orig (Human) | `ours_v2` | **`ours_v3_splus`** | Delta (v3−v2) | Decision vs v2 / FR / Orig | Wall-Clock (Speedup) | Unconn (v2→v3) | DRC (v2→v3) | VIP (v2→v3) | Acute <85° (v2→v3) | Plane-Cut (v2→v3) | 3W mm (v2→v3) |
|---|---:|---:|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|
| `tier1_2layer` (2L) | 9.41 | n/a | 8.96 | **9.21** | **+0.25** | `ADOPT_NEW` / `ADOPT_NEW` / n/a | `0.395 s` (4.26×) | `0 → 0` | `0 → 0` | `15 → 0` | `5 → 5` | `0.0% → 0.0%` | `5.45 → 0.0` |
| `crabby_face` (4L) | 7.02 | 9.18 | 8.88 | **9.09** | **+0.21** | `ADOPT_NEW` / `ADOPT_NEW` / `HYBRID_INCREMENTAL` | `0.277 s` (85.9×) | `0 → 0` | `0 → 1` | `47 → 1` | `8 → 7` | `2.68% → 3.78%` | `5.55 → 13.18` |
| `bunny_mainboard` (4L) | 4.42 | 8.36 | 7.12 | **7.89** | **+0.77** | `ADOPT_NEW` / `ADOPT_NEW` / `HYBRID_INCREMENTAL` | `8.271 s` (8.47×) | `4 → 3` | `0 → 0` | `122 → 12` | `28 → 22` | `2.25% → 3.49%` | `69.15 → 119.13` |
| `crabby_1s` (6L) | 3.95 | 8.42 | 7.08 | **7.58** | **+0.50** | `ADOPT_NEW` / `ADOPT_NEW` / `HYBRID_INCREMENTAL` | `7.766 s` (19.97×) | `2 → 2` | `3 → 0` | `120 → 5` | `35 → 39` | `7.28% → 10.92%` | `98.78 → 87.10` |

### S+ Polish Pass Telemetry (`ours_v3_splus`)

| Board | ML Short-Hop Vias Pruned | Acute Angles Fixed | GND Return-Path Vias Added | SMD VIP Relocated (Post-Phase-C) |
|---|---:|---:|---:|---:|
| `tier1_2layer` | 0 | 0 | 0 (2L) | 0 (`0` left after A*) |
| `crabby_face` | 2 | 3 | 28 | 0 (`1` left after A*) |
| `bunny_mainboard` | 50 | 8 | 48 (cap) | 0 (`12` left after A*) |
| `crabby_1s` | 22 | 1 | 48 (cap) | 0 (`5` left after A*) |
| **Total** | **74** | **12** | **124** | **0 (A* construction eliminated 94.1% upfront)** |

## 3. Engineering Highlights & Astra-low Review Fixes

All S1 + S2-Core features were implemented via **Muse Ember 1.1** (`high`) subagents and audited by **Astra-low** (`gpt-6.3-astra`, `low`), which caught **4 real P1 bugs** and **4 P2 findings** (0 P0) — all resolved and covered by regression tests (`48/48` workspace tests):
1. **P1 #1 (Plane connectivity during via pruning):** `prune_short_hop_vias_ml` inspects same-net copper planes across each via's full span (`plane_owner_at` + polygon check) and never prunes plane-connected vias.
2. **P1 #2 (Physical copper contact vs exact endpoints):** Both `eliminate_acute_angles` and `prune_short_hop_vias_ml` check physical segment/via/pad contact across all removed geometry and scan fixed + mutable vias.
3. **P1 #3 (Polish ordering vs Phase D):** `eliminate_acute_angles` runs **before** Phase D length matching so reported final lengths/skews are never invalidated post-hoc.
4. **P1 #4 (`--export-dru` path safety):** Both `router-cli` and `kicad_route_e2e.py` refuse overwriting source `.kicad_pcb`/`.kicad_pro`/`.kicad_dru`, stage DRU exports atomically, and prevent `_copy_project_sidecars` from clobbering exported `.kicad_dru`.
5. **P2 #5–#8:** Two-level KiCad DRU condition escaping (`'`, `"`, `\`), GND `max_vias` budget enforcement in `insert_return_path_vias`, clearing stale `crosstalk_occ` before Phase C repair, and accurate DesignCon `>= 3W` preferred (with clearance fallback) docs.

## 4. Honest Trade-Offs & Remaining Path to `9.0+` (S3)

- **Outer-Pour Thermal Protection vs. Inner-Plane Cut Trade-Off:** Increasing `pad_proximity_penalty` (`bump=32, cap=96`) around outer-pour pads cured all 3 `starved_thermal` DRC errors on 6L `crabby_1s` (`3 → 0` DRC), but made inner plane layers slightly cheaper than outer-layer detours near outer pours (`plane_cut` rose `+1.1%` to `+3.6%`, pulling `Q2` from `8.42 → 7.95`). Calibrating `plane_step > outer_prox_cap` will recover `Q2 >= 8.5` while keeping `0` starved thermals.
- **Remaining Pad-Center Acute Angles (`5 / 7 / 22 / 39`):** Most remaining `< 85°` pairs are multi-task MST tap segments whose replacement bridge (`M → B` or `A → B`) is blocked by adjacent dense pins or would create a secondary acute angle at `B`. Adding a shared single pad-exit stem in Phase A will eliminate most pad-center acutes by construction.
- **Last 5 Unconnected Airwires (`3` on `bunny_mainboard`, `2` on `crabby_1s`):** Requires multi-rip-up / BGA escape ordering + wider repair neighborhood to reach `4/4 CleanPass` and surpass `orig_existing` (`8.65`).
