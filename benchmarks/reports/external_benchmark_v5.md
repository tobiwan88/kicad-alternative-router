# External Real-World KiCad Benchmark Report v5 (13 Boards, 4L–14L)

- **Generated:** 2026-12-26 (`routing_decision.v2`)
- **Hardware:** Apple M4 (arm64), 10-Core GPU, Metal 4, 32 GB Unified Memory
- **Tools:** KiCad 10.0.7 · Freerouting 2.6.0 (`-mp 10`, timeout `240 s`) · `kicad-route-pcb` Wave 4/4B (`c56eeee`, timeout `300 s`)
- **Raw Data:** [external_benchmark_v5.json](external_benchmark_v5.json) · Previous baseline: [external_benchmark_v4.md](external_benchmark_v4.md)
- **Public Repo:** `https://github.com/tobiwan88/kicad-alternative-router` (`main` at `69b70d3`, CI green on `ubuntu-latest` and `macos-latest`)

> **Important License Note:** All external boards live strictly in gitignored `benchmarks/external_corpus/` and are **never committed**. Twelve boards use permissive/CERN-OHL-P licenses (`0BSD`, `MIT`, `Apache-2.0`, `CERN-OHL-P-2.0`); user-requested `mnt_reform2_mb30` (`CERN-OHL-S-2.0`) is kept strictly local for evaluation only.

---

## 1. Executive Summary

| Metric (All 13 Boards) | `orig_human` | `freerouting_v2_6` (`-mp 10`) | `metal_pcb_v4` (Wave 4/4B) |
|---|---:|---:|---:|
| Completed runs | **13 / 13** | 1 / 13 (`12` timeouts @ `240 s`) | **13 / 13** (`0` timeouts) |
| Avg router wall time | — | `231.96 s` (`n=1`, Olimex) | **`89.28 s`** (`35.1–152.5 s`) |
| Avg E2E wall time (incl. KiCad/DRC) | — | `235.41 s` (`n=1`, Olimex) | **`108.56 s`** |
| Avg Raw `routing_decision.v2` | `5.31` (`1` CP) | `3.13` (`n=1`, `0` CP) | `4.30` (`0` CP) |
| Weighted internal task completion | — | — | `15,850 / 17,310` (**91.57%**) |
| Avg KiCad unconnected items | `1.23` | `110.00` (`n=1`) | `111.31` (total `1,447`) |
| Avg geometric DRC (incl. inherited) | `12.62` | `30.00` (`n=1`) | `44.92` (`604` raw, `125` new sigs) |
| Overlapping drills | `0` | `0` (`n=1`) | **`0` (13 / 13 boards)** |
| Avg 3W parallel crosstalk exposure | `2,210.30 mm` | `9.90 mm` (`n=1`) | **`53.84 mm`** (**41× lower** vs human) |
| Avg inner-plane foreign crossings | `13.72%` | `0.0%` (`n=1`) | **`5.14%`** (**2.7× lower** vs human) |
| Avg small-SMD via-in-pad | `146.54` | `0` (`n=1`) | **`8.38`** (**17× lower** vs human) |

- **Tier-A average (`n=4`, 4L–6L):** Human `4.86` · Metal PCB `4.39` (`50.28 s`, avg `47.75` unconn, `45.41 mm` 3W)
- **Tier-B average (`n=9`, 6L–14L):** Human `5.51` · Metal PCB `4.26` (`106.62 s`, avg `139.56` unconn, `57.58 mm` 3W)

> Note: `newly_introduced_drc_errors` counts unique `(type, description)` signatures against `orig_human`. Multiple identical-message physical violations (for example `drill_out_of_range` on PolarFire or `skew_out_of_range` on H616) collapse into fewer signatures.

---

## 2. Tier-A Wave 3 (`v4`) → Wave 4 (`v5`) Regression & Fix Verification

All Wave 4 target fixes (`09f847f`: per-pad `local_clearance_nm`, NPTH all-layer blocking, `PAD_SHAPE_CUSTOM` anchor preservation, copper `PCB_TEXT` keepouts) verified cleanly on real production boards:

| Board | Metric | Wave 3 (`v4`) | Wave 4/4B (`v5`) | Result |
|---|---|---:|---:|---|
| `olimex_esp32_poe_m2` | `hole_clearance` / total DRC / new sigs | `162` / `187` / `71` | **`0`** / **`24`** / **`5`** | Hole-clearance burst **100% eliminated** (`clearance 6→3`) |
| `glasgow_revC3` | `clearance` / `solder_mask_bridge` / total DRC / new sigs | `2` / `2` / `9` / `4` | **`0`** / **`0`** / **`5`** / **`1`** | `FID8` clearance **fixed**; only `1` new `starved_thermal` |
| `cynthion` | `hole_clearance` / `shorting` / `clearance` / total DRC / new sigs | `2` / `1` / `9` / `26` / `9` | **`0`** / **`0`** / **`6`** / **`20`** / **`4`** | Custom-pad shorts & hole errors **eliminated** (`raw 3.60→3.99`) |
| `buspirate5_rev10a` | total DRC / new sigs / wall | `10` / `0` / `47.6 s` | **`10`** / **`0`** / **`39.0 s`** | Zero regressions; `10` pre-existing `invalid_outline` only |

---

## 3. Full 13-Board Corpus Provenance

| Board | Tier | Stack | Size (mm) | Pads | Airwires | Source (Pinned SHA) | License |
|---|---|---|---|---:|---:|---|---|
| `glasgow_revC3` | A | 4L | 80.1 × 49.1 | 1,149 | 879 | `GlasgowEmbedded/glasgow@dea426cd629d` | `0BSD` |
| `buspirate5_rev10a` | A | 4L | 80.1 × 80.2 | 870 | 655 | `DangerousPrototypes/BusPirate5-hardware@acb9cd667ce6` | `MIT` |
| `olimex_esp32_poe_m2` | A | 4L | 28.3 × 80.3 | 603 | 364 | `OLIMEX/ESP32-POE@a48aefca610e` | `Apache-2.0` |
| `cynthion` | A | 6L+DRU | 56.2 × 56.2 | 1,472 | 1,018 | `greatscottgadgets/cynthion-hardware@40cbd9df5fc5` | `CERN-OHL-P-2.0` |
| `antmicro_ddr5_testbed` | B | 6L | 69.8 × 30.1 | 527 | 255 | `antmicro/ddr5-testbed@5db9286b45b5` | `Apache-2.0` |
| `antmicro_lpddr5_testbed` | B | 6L | 69.8 × 40.2 | 1,096 | 866 | `antmicro/lpddr5-testbed@cea331b8c5e3` | `Apache-2.0` |
| `h616_ddr3_8l` | B | 8L+DRU | 50.2 × 50.2 | 1,171 | 733 | `Bogdan8266/h616-board@a36f341dcf8b` | `CERN-OHL-P-2.0` |
| `antmicro_jetson_orin_8l` | B | 8L+DRU | 120.1 × 60.1 | 2,827 | 1,927 | `antmicro/jetson-orin-baseboard@34f0e7f5fbca` | `Apache-2.0` |
| `antmicro_sodimm_ddr5_12l` | B | 12L+DRU | 138.1 × 102.9 | 2,745 | 1,943 | `antmicro/sodimm-ddr5-tester@05b265a75b87` | `Apache-2.0` |
| `mnt_reform2_mb30` | B | 6L | 276.1 × 93.6 | 2,276 | 1,503 | `reform/reform@73c561875a54` | `CERN-OHL-S-2.0` (local only) |
| `antmicro_kintex_410t_10l` | B | 10L+DRU | 120.1 × 120.1 | 4,823 | 3,250 | `antmicro/kintex-410t-devboard@aeacd840ec3d` | `Apache-2.0` |
| `antmicro_rdimm_ddr5_12l` | B | 12L+DRU | 165.1 × 102.8 | 3,422 | 2,558 | `antmicro/rdimm-ddr5-tester@85de45ca7921` | `Apache-2.0` |
| `antmicro_polarfire_som_14l` | B | 14L+DRU | 55.1 × 40.1 | 2,495 | 1,677 | `antmicro/polarfire-som@1c787f6b8bb9` | `Apache-2.0` |

---

## 4. Head-to-Head Scorecard (`routing_decision.v2`)

| Board | Layers | Human `Raw / RO` (DRC) | FR 2.6 (`-mp 10`) | Metal PCB `Raw` | Wall (s) | Tasks (%) | Unconn | DRC (`new` sigs) | 3W (mm) | Ret % | Pitch (µm) | `wo` |
|---|---:|---|---|---|---|---:|---:|---|---:|---:|---:|---|
| `glasgow_revC3` | 4L | `5.50 / 7.61` (`4`) | `TO 240s` | `5.14` | `38.1` | `729/795` (`91.7%`) | `67` | `5` (`1`) | `46.9` | `50.9` | `150` | `24/0` |
| `buspirate5_rev10a` | 4L | `4.20 / 6.70` (`10`) | `TO 240s` | **`5.50`** | `39.0` | `608/641` (`94.9%`) | `34` | `10` (**`0`**) | `53.3` | `58.3` | `150` | `24/0` |
| `olimex_esp32_poe_m2` | 4L | `4.77 / 7.07` (`11`) | `232.0s` (`3.13`, `110` unc, `63` DRC) | `2.93` | `50.8` | `321/341` (`94.1%`) | `38` | `24` (`5`) | `61.8` | `47.9` | `152` | `12/0` |
| `cynthion` | 6L | `4.98 / 7.48` (`15`) | `TO 240s` | `3.99` | `73.2` | `908/960` (`94.6%`) | `52` | `20` (`4`) | `19.7` | `65.6` | `125` | `24/0` |
| `antmicro_ddr5_testbed` | 6L | `8.79 / 8.79` (`0` CP) | `TO 240s` | **`6.79`** | `35.1` | `245/259` (`94.6%`) | `14` | **`0`** (**`0`**) | **`5.7`** | `54.7` | `100` | `12/0` |
| `antmicro_lpddr5_testbed` | 6L | `5.50 / 8.02` (`5`) | `TO 240s` | `3.60` | `86.1` | `799/870` (`91.8%`) | `69` | `7` (`1`) | `89.9` | `95.4` | `100` | `24/0` |
| `h616_ddr3_8l` | 8L | `4.48 / 6.11` (`1`) | `TO 240s` | `4.12` | `81.7` | `588/664` (`88.6%`) | `77` | `102` (`49`) | `58.1` | `83.4` | `100` | `24/0` |
| `antmicro_jetson_orin_8l` | 8L | `5.07 / 7.57` (`25`) | `TO 240s` | `3.55` | `118.5` | `1771/1896` (`93.4%`) | `124` | `116` (`38`) | `62.1` | `57.3` | `175` | `24/0` |
| `antmicro_sodimm_ddr5_12l` | 12L | `5.25 / 7.75` (`13`) | `TO 240s` | `4.86` | `96.4` | `1859/1959` (`94.9%`) | `98` | `20` (`9`) | `12.4` | `71.1` | `275` | `24/0` |
| `mnt_reform2_mb30` | 6L | `4.98 / 6.60` (`1`) | `TO 240s` | `3.72` | `140.9` | `1217/1423` (`85.5%`) | `188` | **`1`** (**`0`**) | `136.8` | `21.1` | `300` | `24/0` |
| `antmicro_kintex_410t_10l` | 10L | `5.02 / 6.73` (`34`) | `TO 240s` | `4.18` | `124.4` | `2927/3234` (`90.5%`) | `300` | `25` (`6`) | `136.3` | `67.8` | `275` | `24/0` |
| `antmicro_rdimm_ddr5_12l` | 12L | `5.26 / 6.97` (`19`) | `TO 240s` | `4.39` | `152.5` | `2400/2573` (`93.3%`) | `169` | `31` (`7`) | **`4.1`** | `72.6` | `300` | `24/0` |
| `antmicro_polarfire_som_14l` | 14L | `5.24 / 7.62` (`27`) | `TO 240s` | `3.09` | `124.0` | `1478/1695` (`87.2%`) | `217` | `243` (`5`) | `12.8` | `93.3` | `125` | `24/0` |

Note: `RO` = Routing-Only score excluding pre-existing KiCad errors matching `orig_human`. For `metal_pcb_v4`, only matching `(type, description)` signatures are excluded — inherited errors whose descriptions changed (e.g. `starved_thermal`, `drill_out_of_range`, `footprint_type_mismatch`) still penalize `raw` / `RO`.

---

## 5. Honest Findings & Wave 5 → Wave 7 Roadmap (Astra S+ Review)

1. **Mega-board scaling is solved:** Wave 4B (`c56eeee`) eliminated every timeout across all 13 real-world boards (`4L–14L`, up to `4,823` pads / `3,250` airwires) in **`35–152 s`**, while Freerouting 2.6 timed out on **`12/13`** boards at `240 s`.
2. **Wave 4 DRC fidelity wins held across the full corpus:** `olimex` `hole_clearance` dropped `162 → 0`, `glasgow` `clearance` dropped `2 → 0`, `antmicro_ddr5_testbed` hit **`0` DRC / `0` new**, `buspirate5` and `mnt_reform2_mb30` hit **`0` new DRC**, and `overlapping_drills == 0` across all `13/13` boards.
3. **Matched Freerouting quality comparison remains `n=1` (`olimex_esp32_poe_m2`):** On Olimex, Metal PCB was **4.6× faster** (`50.8 s` vs `232.0 s`), had **2.9× fewer unconnected items** (`38` vs `110`), **2.6× fewer DRC errors** (`24` vs `63`), and **10.9× higher return-via coverage** (`47.9%` vs `4.4%`). Because Freerouting timed out on the other 12 boards, a corpus-wide matched routing-quality average is unavailable.
4. **Top measured gaps holding back S+ CleanPass (from Astra `gpt-6.3-astra` high review on `69b70d3`):**
   - **P0.1 — PathFinder history erasure:** `pathfinder.rs` removes overused paths (`occ 2 → 1`) *before* calling `update_history`, erasing contested-cell learning.
   - **P0.2 — BGA grid aliasing:** `313 / 398` combined SODIMM + Kintex opens touch the two main FPGAs; at `275 µm` grid pitch, the `200 µm` legal channel between `0.5 mm` pads on `1.0 mm` centres can vanish entirely.
   - **P0.3 — Native KiCad `.kicad_dru` & copper graphics gaps:** `h616_ddr3_8l` (`45` `items_not_allowed`, `53` `skew_out_of_range`), `antmicro_jetson_orin_8l` (`63` `clearance` incl. `clearance_PoE`, `23` `hole_clearance`), `antmicro_sodimm_ddr5_12l` (footprint copper graphics), and `antmicro_polarfire_som_14l` (`199` `drill_out_of_range` in 1 new signature).
   - **P0.4 — `wo = 24/0` on all 13 boards:** `windows_scanned` counts selections before the loop/deadline, `synth_task` loses winning multi-pad terminal identity, `foreign.rs` excludes `hot.net_id` (the primary plane-cut offender!), and `collect_live_blocks` omits widths/clearances.
   - **P0.5 — Internal vs KiCad parity:** Final `routed_tasks` reports Phase-C `committed` before rescue/window-opt, and `thermal_risk` misses inner-layer thermals.
5. **Recommended Next Waves:**
   - **Wave 5:** Fix PathFinder history snapshot ordering, window rejection telemetry + terminal identity + clearance-true live blocks, plane-cut eligibility, native DRU/PoE/NPTH/copper-graphics compilation, and true post-polish metrics.
   - **Wave 6:** Package-aware BGA escape planner (local `25–75 µm` refinement with through-vias, since SODIMM/Kintex disable microvias), hierarchical global→detailed capacity routing, and shared multi-net transaction engine.
   - **Wave 7:** Delay-aware high-speed routing (`ps` units, via/package delay, reserved tuning corridors), batched Metal window dispatches (`128`/batch), and MLX ranking once real positive/negative decision traces are logged.
