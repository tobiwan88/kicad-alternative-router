# Wave 3 External Real-World KiCad Benchmark (`routing_decision.v2`)

Measured on **Apple M4 (arm64), 10-Core GPU, Metal 4, 32 GB Unified Memory**, **KiCad 10.0.7**, **Freerouting CLI v2.6.0 (`-mp 10`)**, and **`metal_pcb_v4`** (release binary after `Auto`-arm Metal window unlock + keepout polygon-hole fix). All 4 boards ran **sequentially** on uncontended hardware with a `240 s` per-router timeout. Raw data: [external_benchmark_v4.json](external_benchmark_v4.json). Runner: [run_external_benchmark.py](../run_external_benchmark.py).

## 1. Corpus Provenance (Permissive Licenses, Pinned SHAs)

External boards are downloaded into gitignored `benchmarks/external_corpus/` and never committed to this repo.

| Board | Repository & Commit | License | Layers | Size (mm) | Pads | Nets | Airwires | Zones | Human Segs / Vias / WL |
| :--- | :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `glasgow_revC3` | `GlasgowEmbedded/glasgow@dea426cd629d` | `0BSD` | 4L | 80.1 × 49.1 | 1,149 | 226 | 879 | 31 | 4,715 / 416 / 4,437.02 mm |
| `buspirate5_rev10a` | `DangerousPrototypes/BusPirate5-hardware@acb9cd667ce6` | `MIT` | 4L | 80.05 × 80.2 | 870 | 183 | 655 | 15 | 2,417 / 547 / 3,513.03 mm |
| `olimex_esp32_poe_m2` | `OLIMEX/ESP32-POE@a48aefca610e` | `Apache-2.0` | 4L | 28.25 × 80.25 | 603 | 101 | 364 | 628 | 2,528 / 233 / 3,672.69 mm |
| `cynthion` | `greatscottgadgets/cynthion-hardware@40cbd9df5fc5` | `CERN-OHL-P-2.0` | 6L | 56.15 × 56.15 | 1,472 | 337 | 1,018 | 57 (+DRU) | 3,484 / 651 / 3,998.32 mm |

Board roles:
- **`glasgow_revC3`**: Lattice iCE40HX8K FPGA + Cypress FX2LP USB + dual programmable level shifters. Contains a **perimeter keepout zone with a board-sized interior hole** (`HoleCount=1`, DSN `(window (polygon ...))`).
- **`buspirate5_rev10a`**: RP2040 multi-protocol bus debugger with programmable PSU, LCD, level shifters, microSD.
- **`olimex_esp32_poe_m2`**: Commercial ESP32 + LAN8710 100 Mbps Ethernet PHY + isolated PoE + LiPo charger (628 copper zones).
- **`cynthion`**: 6-layer Lattice ECP5 FPGA + triple USB 2.0 High-Speed protocol analyzer with custom `.kicad_dru`.

## 2. Suite Summary (`routing_decision.v2`)

| Competitor | Completed | Raw Score Avg | Routing-Only Avg¹ | CleanPass | Unconn Avg | Geo DRC Avg | Ovlp Drills | Ret-Via Cov Avg | 3W Exposure Avg | Router Wall Avg | E2E Wall Avg |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **`orig_human`** | 4 / 4 | 4.86 | 7.22 | 0 / 4 | 0.25 | 9.75 | 0 | 45.06 % | 1,212.94 mm | n/a | n/a |
| **`freerouting_v2_6` (`-mp 10`)** | **1 / 4** | 3.13 (n=1) | 3.13 (n=1) | 0 / 1 | 110.0 | 30.0 | 0 | 4.41 % | 9.90 mm | 234.58 s | 238.52 s |
| **`metal_pcb_v4`** | **4 / 4** | 4.33 | 4.41 | 0 / 4 | 43.5 | 53.5 | 0 | **58.01 %** | **41.24 mm** | **56.55 s** | **62.98 s** |

¹ **Routing-Only (`routing_score_excl_preexisting`)** removes only pre-existing non-routing KiCad 7→10 errors (`footprint_type_mismatch`, `invalid_outline`, `courtyards_overlap`, `solder_mask_bridge`, or exact `orig_human` signature matches) before calling `score_ee_metrics`. Raw `routing_decision.v2` scores remain primary.

### Average Pillar Scores (All Completed Runs)

| Competitor | Q1 DRC/Compl. | Q2 Return/Planes | Q3 Vias | Q4 Topo/3W | Q5 DFM | Q6 Power/Agility |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| `orig_human` (n=4) | 0.02 | 4.67 | 8.86 | 7.92 | 3.72 | 8.75 |
| `freerouting_v2_6` (n=1) | 0.00 | 0.00 | 9.30 | 6.81 | 3.35 | 2.15 |
| `metal_pcb_v4` (n=4) | 0.00 | 4.20 | 7.89 | **8.95** | **4.08** | 4.38 |

## 3. Per-Board Results

| Board | Competitor | Status | Tasks Routed | Raw / RO¹ | CP | Unconn | Total DRC (New²) | Geo / ST | Ovlp | VIP sm / ep | Acute | Plane Cut % | Ret-Via % | 3W (mm) | Vias (sig/aw) | WL (mm) | Router / E2E (s) | Metal Batches (wo) | Decision vs Human |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `glasgow_revC3` | `orig_human` | OK | — | 5.50 / 7.61 | No | 0 | 4 (—) | 4 / 0 | 0 | 8 / 0 | 46 | 5.71 % | 41.82 % | 937.82 | 416 (0.25) | 4,437.02 | — | — | — |
| `glasgow_revC3` | `freerouting_v2_6` | **TIMEOUT** | — | — | — | — | — | — | — | — | — | — | — | — | — | — | >240.01 s | — | — |
| `glasgow_revC3` | `metal_pcb_v4` | OK | 732 / 795 (92.1 %) | 5.28 / 5.28 | No | 64 | 9 (**+4**) | 8 / 1 | 0 | 11 / 0 | 60 | 6.37 % | **49.85 %** | **71.38** | 608 (0.37) | 3,158.70 | **50.15 / 54.86** | 9 (12/0) | `BLOCKED` (-0.22) |
| `buspirate5_rev10a` | `orig_human` | OK | — | 4.20 / 6.70 | No | 0 | 10 (—) | 10 / 0 | 0 | 0 / 0 | 78 | 38.00 % | 53.39 % | 817.00 | 547 (0.36) | 3,513.04 | — | — | — |
| `buspirate5_rev10a` | `freerouting_v2_6` | **TIMEOUT** | — | — | — | — | — | — | — | — | — | — | — | — | — | — | >240.01 s | — | — |
| `buspirate5_rev10a` | `metal_pcb_v4` | OK | 609 / 641 (95.0 %) | **5.50** / 5.81 | No | 32 | 10 (**+0**) | 10 / 0 | 0 | 4 / 0 | 83 | **8.19 %** | **67.08 %** | **34.06** | 596 (0.50) | 3,014.64 | **47.62 / 54.20** | 12 (12/0) | `BLOCKED` (+1.30) |
| `olimex_esp32_poe_m2` | `orig_human` | OK | — | 4.77 / 7.07 | No | 1 | 11 (—) | 10 / 1 | 0 | 2 / 0 | 135 | 18.72 % | 30.13 % | 2,039.56 | 233 (0.43) | 3,672.69 | — | — | — |
| `olimex_esp32_poe_m2` | `freerouting_v2_6` | OK | — | 3.13 / 3.13 | No | 110 | 63 (+13) | 30 / 33 | 0 | 0 / 0 | **1** | **0.00 %** | 4.41 % | **9.90** | 84 (0.19) | 906.52 | 234.58 / 238.52 | — | `BLOCKED` (-1.64) |
| `olimex_esp32_poe_m2` | `metal_pcb_v4` | OK | 325 / 341 (95.3 %) | 2.96 / 2.96 | No | **32** | 187 (+71) | 173 / 14 | 0 | 0 / 1 | 32 | 18.22 % | **46.95 %** | 31.98 | 373 (0.77) | 2,593.51 | **34.15 / 37.99** | 12 (12/0) | `BLOCKED` (-1.81) |
| `cynthion` | `orig_human` | OK | — | 4.98 / 7.48 | No | 0 | 15 (—) | 15 / 0 | 0 | 27 / 12 | 43 | 11.73 % | 54.90 % | 1,057.40 | 651 (0.20) | 3,998.32 | — | — | — |
| `cynthion` | `freerouting_v2_6` | **TIMEOUT** | — | — | — | — | — | — | — | — | — | — | — | — | — | — | >240.01 s | — | — |
| `cynthion` | `metal_pcb_v4` | OK | 911 / 960 (94.9 %) | 3.60 / 3.60 | No | 46 | 26 (**+9**) | 23 / 3 | 0 | **14 / 0** | 63 | 11.69 % | **68.17 %** | **27.56** | 819 (0.39) | 3,364.67 | **94.28 / 104.87** | 12 (12/0) | `BLOCKED` (-1.38) |

² `New` = unique `(type, description)` DRC error signatures absent from `orig_human`.

**Matched-board head-to-head (`olimex_esp32_poe_m2`, only board where Freerouting v2.6 finished within 240 s):**
- Router speedup: **`6.87×`** (`34.15 s` vs `234.58 s`).
- E2E speedup: **`6.17×`** (`37.99 s` vs `238.52 s`).
- Unconnected items: **`32` vs `110`** (`3.4×` fewer opens); starved thermals: **`14` vs `33`** (`2.4×` fewer).
- `metal_v4_vs_freerouting` Decision: `BLOCKED` (`-0.17`, due to `173` geometric DRC errors, predominantly `162` `hole_clearance`).

## 4. Critical Real-World Findings & Next Frontiers

1. **P0 CAD-Geometry Bug Caught & Fixed (`keepout` polygon holes):**
   - Initial `glasgow_revC3` pre-flight routed only **`4 / 795` tasks** (`0` vias, `499` unconnected) because its perimeter keepout zone carries a board-sized cutout hole (`HoleCount=1`, DSN `(window (polygon ...))`). Both `kicad_board_io.py` and `dsn-ses-io`/`grid-core`/`drc-check` previously dropped holes, turning 100 % of `F.Cu` and `B.Cu` into solid keepout.
   - Fixed end-to-end (`geom.rs`, `dsn.rs`, `kicad_board_io.py`, `ir.rs`, `grid.rs`, `drc-check`) with unit tests; `glasgow_revC3` jumped immediately from **`4 / 795` → `732 / 795` (92.1 %)**, `608` vias, and only **`+4` new DRC errors**.
2. **Apple Silicon M4 Metal Window Dispatch Verified Live:**
   - Unlocking `BackendMode::Auto` in `portfolio.rs` activated M4 Metal local-window batches on **4 / 4 boards** (`9–12` batches, `536–767 ms` GPU time). Winning arms spanned `metal_assisted_dogbone`, `m1_low_via`, `split_m1_fast`, and `split_plane_8`.
3. **Where `metal_pcb_v4` Shines Today:**
   - Completes **4 / 4** dense 4L–6L production boards in **34–94 s** (Freerouting timed out on **3 / 4** at `240 s`).
   - **`0` overlapping drills** on all 4 boards.
   - **`0` newly introduced DRC errors** on `buspirate5_rev10a`, `+4` on `glasgow_revC3`, `+9` on 6L `cynthion`.
   - **Higher return-via coverage than human layouts on 4 / 4 boards** (`58.01 %` avg vs `45.06 %`, `+12.95` pp).
   - **Halved small-SMD via-in-pad on 6L `cynthion`** (`14` vs `27`, `via_in_smd_pad_relocated=15`, `vip_ep=0` vs `12`).
   - **Reduced `buspirate5_rev10a` inner-plane cuts** from `38.0 %` (human) to **`8.19 %`**.
   - **Strong 3W crosstalk separation** (`41.24 mm` avg vs `1,212.94 mm` human; note caveat that human boards carry higher completion and deliberately routed parallel buses).
4. **Honest Engineering Gaps for Wave 4 (Why All 4 External Boards Are Still `BLOCKED`):**
   - **`olimex_esp32_poe_m2` `hole_clearance` burst (`162` total, `+64` new):** Likely driven by interaction between Olimex's **628 copper/stitching zones** and via/track-to-hole clearance rules; needs targeted inspection of `hole_clearance` items vs `BoardIR` rules.
   - **Last-5 % completion gap (`32–64` unconnected items per board, `avg 43.5`):** `repair_rounds=9` saturates before closing dense FPGA/MCU escape fanouts.
   - **`window_opt` accepted `0 / 12` windows on all 4 boards:** Metal local-window batches ran cleanly (`< 0.8 s`), but none beat the strict whole-board oracle without deeper multi-blocker rip-up inside `window_opt/metal_dispatch.rs`.
   - **KiCad 7→10 migration errors on shipped `orig_human` boards:** Every shipped PCB carries pre-existing DRC errors in KiCad 10 (`footprint_type_mismatch`, `invalid_outline`, `courtyards_overlap`, `solder_mask_bridge`, `shorting_items`), giving `0 / 4` raw CleanPass even for human layouts.
