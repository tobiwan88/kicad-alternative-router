# M1 Evaluation: Original vs. Freerouting 2.6.0 vs. Rust M1 (Single-Thread CPU)

- **Datum:** 2026-12-25
- **Hardware:** Apple M4 (`arm64`), 10-Core GPU, Metal 4, 32 GB Unified Memory
- **DRC-Referee:** `/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli` `10.0.7` (`pcb drc --refill-zones --severity-error --format json`)
- **Baseline:** `freerouting-cli` `v2.6.0` (native macOS ARM64, `--router.autorouter.max_passes=10`; Hinweis: der Lauf ohne explizites `max_passes`-Flag lief auf allen 3 realen Boards in das 180-s-Timeout)
- **Kandidat:** `router-cli` (`rust_m1`, Clean-Room `MIT OR Apache-2.0`, 1 CPU-Thread, **noch ohne Rayon/Metal**, Median aus 3 frischen Cold-Process-Läufen)
- **Rohdaten:** [m1_vs_freerouting.json](file:///Users/tobi/.t3/projects/kicad-alternative-router/benchmarks/reports/m1_vs_freerouting.json) · Harness: [harness.py](file:///Users/tobi/.t3/projects/kicad-alternative-router/benchmarks/harness.py)

---

## 1. Gesamtergebnis (4 Boards, davon 3 reale Crabby/Bunny-PCBs)

| Board | Lagen / Pads / Netze / Airwires | Engine | Wall-Clock (ms) | Speedup vs. FR | Clean Pass | Unconn | KiCad DRC (gesamt / Typen) | Vias (V/AW) | WL (mm) | Peak RSS (MB) | Det. |
|---|---|---|---:|---:|:---:|---:|---|---:|---:|---:|:---:|
| **`tier1_2layer`** | 2L / 52 / 12 / 40 | Original | — | — | `False` | 40 | `0` | 0 (0.00) | 0.0 | — | — |
| | | Freerouting 2.6.0 | 1.683,2 | 1,0× | **`True`** | 0 | `0` | **12** (0.30) | 405,6 | 143,1 | — |
| | | **Rust M1 (ST)** | **78,2** *(cold: 263,1; warm: 78,0 / 78,2)* | **`21,5×`** | **`True`** | **0** | **`0`** | 29 (0.73) | **373,4** (-7,9 % vs. FR) | **6,7** (`21,4×` ↓) | `True` |
| **`crabby_face`** | 4L / 177 / 28 / 135 | Original | — | — | `True` | 0 | `0` | 107 (0.79) | 560,6 | — | — |
| | | Freerouting 2.6.0 | 23.795,3 | 1,0× | `False` | 11 | `5` (`starved_thermal: 5`) | 69 (0.51) | 463,1 | 394,4 | — |
| | | **Rust M1 (ST)** | **144,9** *(146,6 / 144,9 / 143,7)* | **`164,3×`** | **`True`** | **0** | **`0`** | 145 (1.07) | **377,4** (-32,7 % vs. Orig, -18,5 % vs. FR) | **10,9** (`36,2×` ↓) | `True` |
| **`bunny_mainboard`** | 4L / 368 / 71 / 240 | Original | — | — | `True` | 0 | `0` | 825 (3.44) | 3.072,9 | — | — |
| | | Freerouting 2.6.0 | 70.059,2 | 1,0× | `False` | 51 | `0` | 157 (0.65) | 3.122,6 | 738,1 | — |
| | | **Rust M1 (ST)** | **3.888,2** *(3.856,9 / 3.888,2 / 3.967,3)* | **`18,0×`** | **`True`** | **0** | **`0`** | **399** (1.66; -51,6 % vs. Orig) | **2.865,7** (-6,7 % vs. Orig, -8,2 % vs. FR) | **72,3** (`10,2×` ↓) | `True` |
| **`crabby_1s`** | 6L / 555 / 107 / 396 | Original | — | — | `True` | 0 | `0` | 483 (1.22) | 2.573,4 | — | — |
| | | Freerouting 2.6.0 | 155.070,5 | 1,0× | `False` | 20 | `8` (`edge: 1, track_width: 2, starved_thermal: 5`) | 185 (0.47) | 2.223,9 | 704,3 | — |
| | | **Rust M1 (ST)** | **2.633,6** *(2.655,5 / 2.633,6 / 2.628,8)* | **`58,9×`** | `False` | **1** *(Zone-Split)* | `7` (`starved_thermal: 7`, **0 geometrische Fehler**) | **442** (1.12; -8,5 % vs. Orig) | **2.012,5** (-21,8 % vs. Orig, -9,5 % vs. FR) | **40,8** (`17,3×` ↓) | `True` |

**Aggregierte Kennzahlen:**
- **Gesamtzeit über alle 4 Boards:** Freerouting `250.608,3 ms` (`250,6 s`) → Rust M1 **`6.744,9 ms` (`6,7 s`)** = **`37,2×` aggregierter Speedup** (geometrisches Mittel: **`44,0×`**) — bereits **Single-Threaded** weit über dem M2-Ziel von `10×`.
- **Clean-Pass-Quote:** Freerouting `1 / 4` (`tier1_2layer`) → Rust M1 **`3 / 4`** (`tier1_2layer`, `crabby_face`, `bunny_mainboard`).
- **Bit-Determinismus (`sha256` über 3 Läufe):** `4 / 4` identisch (`True`).
- **Geometrische DRC-Fehler (Shorts, Clearance, Hole, Edge, Keepout, Track-Width):** Freerouting `3` (auf `crabby_1s`: `1× copper_edge_clearance`, `2× track_width`) → Rust M1 **`0` auf allen 4 Boards** (und `internal_drc = 0` auf allen 4 Boards).

---

## 2. Qualitative Bewertung der Routing-Ergebnisse (Crabby & Bunny)

### `crabby_face` (4 Lagen, 36,05×24,05 mm, 10 Keepouts, GND + Split 3V3/1V8)
- **Qualität:** **Vollständiger Clean Pass (`0` unconn, `0` DRC)** in **`144,9 ms`** (`164,3×` schneller als Freerouting, das `11` offene Verbindungen und `5` `starved_thermal` zurückließ).
- **Kupfer & Vias:** `-32,7 %` kürzere Gesamtleiterbahnlänge als das Original (`377,4 mm` vs. `560,6 mm`). Die höhere Via-Anzahl (`145` vs. `107`) kommt direkt durch saubere Plane-Drops einzelner SMD-Pads (`GND`, `3V3`, `1V8`) in `In1.Cu`/`In2.Cu` — elektrisch sehr günstig, aber bei Bedarf via Kostenfaktor optimierbar.
- **Keepouts & Off-Grid-Pads:** Alle 10 Keepouts und alle 169 benannten Pads (`0 nm` Parser-Abweichung in Gate 4A) fehlerfrei eingehalten.

### `bunny_mainboard` (4 Lagen, 70,15×96,15 mm, Dual-GND-Planes, Default + Supply Netclasses)
- **Qualität:** **Vollständiger Clean Pass (`0` unconn, `0` DRC)** in **`3,89 s`** (`18,0×` schneller als Freerouting, das `51` unrouted Verbindungen offenließ!).
- **Kupfer & Vias:** **`-51,6 %` weniger Vias** als das handgeroutete Original (`399` vs. `825`, da das Original viele Stitching-Vias enthält) und **`-6,7 %` kürzere Leiterbahnlänge** (`2.865,7 mm` vs. `3.072,9 mm`).
- **Ehrliche Einordnung:** Da das Original `825` Vias als GND-Stitching nutzt, liefert der Autorouter logisch/elektrisch 100 % Konnektivität mit deutlich weniger Vias — für reale Serienfertigung (Thermik/EMV/Stromtragfähigkeit der `Supply`-Rails) sollte ein abschließender Stitching-Via- und Strombreiten-Check erfolgen.

### `crabby_1s` (6 Lagen, 65,10×55,10 mm, 30 Zonen/Planes/Keepouts + `crabby.kicad_dru`)
- **Qualität:** **Kein geometrischer DRC-Fehler** (insb. `crabby.kicad_dru` `0,30 mm` inner PTH `hole_clearance` & `0,15 mm` `U3` LGA-Regel eingehalten — im Gegensatz zu Freerouting mit `20` unrouted, `1× copper_edge_clearance` und `2× track_width`!).
- **Verbleibender 1 `unconnected_item`:** Kein offener Pad-zu-Pad-Draht — **alle 555 Pads sind verbunden!** Die einzige KiCad-Meldung betrifft eine getrennte Kupferinsel in **`Zone [/3V3_LOGIC] on In2.Cu, priority 2`** (ein Signal-/Via-Durchgang auf `In2.Cu` hat das Split-Plane zerteilt).
- **Verbleibende `7` `starved_thermal`:** Ausschließlich Thermal-Relief-Spokes auf den äußeren Kupferflächen (`F.Cu`: `R63:2`, `J6:4`, `C13:2`, `U9:2`, `C11:2`, `J4:2 [/VBAT_IN]`; `B.Cu`: `J6:4`). Ursache: Unser `drc-check` prüft exakt alle Kupfer-Geometrien/Clearances, bildet aber KiCad's **Zone-Pour-Thermal-Spoke-Heuristik** und **Zone-Island-Splitting** noch nicht ab.
- **Laufzeit & Kupfer:** `2,63 s` (`58,9×` schneller als Freerouting), `-21,8 %` kürzere WL als das Original (`2.012,5 mm` vs. `2.573,4 mm`), `-8,5 %` weniger Vias (`442` vs. `483`).

### `tier1_2layer` (2 Lagen, 34×26 mm, synthetisches Benchmark-Board)
- **Qualität:** **Clean Pass (`0` unconn, `0` DRC)** in **`78,2 ms`** (`21,5×` schneller als Freerouting; Warm-Runs `78,0–78,2 ms`, erster Cold-Run `263,1 ms`).
- **Trade-off:** `-7,9 %` kürzere WL (`373,4 mm` vs. `405,6 mm`), aber **`29` Vias vs. `12` bei Freerouting** — auf 2-Lagen-Boards hat Freeroutings Push-and-Shove-/Optimizer-Pass noch klare Vorteile bei der Via-Minimierung.

---

## 3. Profiling-Breakdown & Engpass-Analyse für M2 (Rayon + Metal Compute)

| Board | Grid-Zellen (Pitch) | `grid_ms` | `pathfinder_ms` (%) | `repair_polish_ms` (%) | `drc_ms` | `total_ms` | Iter. / Rep. |
|---|---:|---:|---:|---:|---:|---:|---:|
| `tier1_2layer` | 58.800 (175 µm) | 1,04 | **60,44** (82 %) | 10,47 (14 %) | 0,12 | 73,52 | 12 / 1 |
| `crabby_face` | 115.092 (175 µm) | 8,98 | **97,07** (70 %) | 19,33 (14 %) | 0,44 | 138,32 | 7 / 2 |
| `bunny_mainboard` | 1.199.952 (150 µm) | 54,12 | **2.901,12** (73 %) | 934,59 (24 %) | 1,17 | 3.959,62 | 7 / 4 |
| `crabby_1s` | 707.208 (175 µm) | 14,31 | **2.087,66** (80 %) | 487,92 (19 %) | 1,16 | 2.622,10 | 9 / 7 |

**Konkrete Folgerungen für M2:**
1. **`pathfinder_ms` dominiert mit 70–82 %** — genau der Hot-Path für Rayon-Batch-Parallelisierung (unabhängige Conflict-Graph-Batches) und Apple-Silicon-Metal-Compute (`separable_prefix_min_3d` oberhalb des dynamischen Crossover-Thresholds `B_min`, `C_min`).
2. **Auf `tier1_2layer` (58k Zellen) und `crabby_face` (115k Zellen)** liegt die Gesamtlaufzeit bereits bei `78–145 ms` — hier wäre Metal-Dispatch-Overhead laut ADR-001 kontraproduktiv; diese Boards bleiben sauber auf dem CPU-Pfad.
3. **Echte Skalierungs-Kandidaten für Metal** sind große Boards wie `bunny_mainboard` (**1,2M Zellen**) und `crabby_1s` (**707k Zellen**) sowie noch größere D3-C/Backplane-Boards.
4. **Nächste Qualitäts-Baustellen (M2 / M2.5):**
   - **Zone-Island-Check & Thermal-Spoke-Schutz** (behebt die einzige offene `/3V3_LOGIC`-Insel und die `7` `starved_thermal` auf `crabby_1s` → `4/4` Clean Pass!).
   - **2L-Via-Optimizer** (Phase-C Via-Elimination / lokales Push-and-Shove, um `tier1_2layer` von `29` Richtung `≤ 15` Vias zu senken).
   - **Diff-Pairs & Length-Matching / Meander** (z. B. `/C1P`/`/C1N`, `/C2P`/`/C2N` auf `crabby_face`).
