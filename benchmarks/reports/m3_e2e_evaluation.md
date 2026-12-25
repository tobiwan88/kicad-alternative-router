# M3 & E2E Evaluation: Drop-In Freerouting-Ersatz für KiCad 10 (Rust + Metal + Policy API)

- **Datum:** 2026-12-25
- **Hardware:** Apple M4 (`arm64`), 10 CPU-Kerne, 10 GPU-Kerne, Metal 4, 32 GB Unified Memory
- **Lizenz:** Strikte Clean-Room-Implementierung unter **`MIT OR Apache-2.0`** (0 GPL-3.0-Code)
- **DRC-Referee:** `/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli` `10.0.7` (`pcb drc --refill-zones --severity-error --format json`)
- **Rohdaten:** [m3_e2e_results.json](file:///Users/tobi/.t3/projects/kicad-alternative-router/benchmarks/reports/m3_e2e_results.json) · M1-Baseline: [m1_evaluation.md](file:///Users/tobi/.t3/projects/kicad-alternative-router/benchmarks/reports/m1_evaluation.md) · M2-Analyse: [m2_evaluation.md](file:///Users/tobi/.t3/projects/kicad-alternative-router/benchmarks/reports/m2_evaluation.md)

---

## 1. Gesamtergebnis: Original vs. Freerouting 2.6.0 vs. Rust M1 vs. Rust M3 E2E & DSN-Only

*Sämtliche Läufe erfolgten auf Kopien — keine Originaldatei unter `/Users/tobi/Documents/crabby/` oder `/Users/tobi/Documents/worskpace/` wurde verändert.*

| Board | Engine / Modus | Wall-Clock (ms) | Speedup vs. FR | Clean Pass | Unconn | KiCad DRC (Fehler / Typen) | Vias | WL (mm) | Det. (`sha256`) |
|---|---|---:|---:|:---:|---:|---|---:|---:|:---:|
| **`tier1_2layer`** (2L, 52 Pads) | Original | — | — | `False` | 40 | `0` | 0 | 0,0 | — |
| | Freerouting 2.6.0 (`mp=10`) | 1.683,2 | 1,0× | **`True`** | 0 | `0` | **12** | 405,6 | — |
| | Rust M1 (ST) | **78,2** | **`21,5×`** | **`True`** | 0 | `0` | 29 | **373,4** | `True` |
| | **Rust M3 E2E (`kicad-route-pcb`)** | 484,8 *(intern 317,5; gesamt E2E 2.118,8)* | `3,5×` | **`True`** | **0** | **`0`** | 29 | 373,6 | **`True`** |
| | **Rust M3 DSN-Only (ohne `--meta`)** | 210,9 | `8,0×` | **`True`** | **0** | **`0`** | 28 *(elim2l=2)* | 385,5 | — |
| **`crabby_face`** (4L, 177 Pads) | Original | — | — | `True` | 0 | `0` | 107 | 560,6 | — |
| | Freerouting 2.6.0 (`mp=10`) | 23.795,3 | 1,0× | `False` | 11 | `5` (`starved_thermal: 5`) | 69 | 463,1 | — |
| | Rust M1 (ST) | **144,9** | **`164,3×`** | **`True`** | 0 | `0` | 145 | **377,4** | `True` |
| | **Rust M3 E2E (`kicad-route-pcb`)** | **192,3** *(gesamt E2E 2.254,8)* | **`123,8×`** | **`True`** | **0** | **`0`** | 143 | 418,1 | **`True`** |
| | **Rust M3 DSN-Only (ohne `--meta`)** | 220,9 | `107,7×` | `False` | **0** | `1` (`starved_thermal: 1`) | 140 | 421,7 | — |
| **`bunny_mainboard`** (4L, 368 Pads) | Original | — | — | `True` | 0 | `0` | 825 | 3.072,9 | — |
| | Freerouting 2.6.0 (`mp=10`) | 70.059,2 | 1,0× | `False` | 51 | `0` | 157 | 3.122,6 | — |
| | Rust M1 (ST) | **3.888,2** | **`18,0×`** | **`True`** | **0** | **`0`** | 399 | 2.865,7 | `True` |
| | **Rust M3 E2E (`kicad-route-pcb`)** | 8.435,5 *(gesamt E2E 12.425,5)* | `8,3×` | `False` | 2 | **`0`** | 425 | **2.773,3** | **`True`** |
| | **Rust M3 DSN-Only (ohne `--meta`)** | 7.354,1 | `9,5×` | `False` | 3 | **`0`** | 349 | 2.707,6 | — |
| **`crabby_1s`** (6L, 555 Pads) | Original | — | — | `True` | 0 | `0` | 483 | 2.573,4 | — |
| | Freerouting 2.6.0 (`mp=10`) | 155.070,5 | 1,0× | `False` | 20 | `8` (`edge: 1, width: 2, thermal: 5`) | 185 | 2.223,9 | — |
| | Rust M1 (ST) | **2.633,6** | **`58,9×`** | `False` | 1 | `7` (`starved_thermal: 7`) | 442 | **2.012,5** | `True` |
| | **Rust M3 E2E (`kicad-route-pcb`)** | 7.658,1 *(gesamt E2E 13.598,5)* | **`20,3×`** | `False` | **0** | **`2`** (`starved_thermal: 2`, `stitch=2`) | 443 | 2.141,5 | **`True`** |
| | **Rust M3 DSN-Only (ohne `--meta`)** | 9.467,3 *(metal mb=256)* | `16,4×` | `False` | 1 | `8` (`edge: 1, thermal: 7`) | 462 | 2.205,4 | — |
| **Gesamt (4 Boards)** | **Freerouting 2.6.0 (`mp=10`)** | `250.608,2 ms` (`250,6 s`) | `1,0×` | `1 / 4` | **82** | `13` *(3 geometrisch)* | — | — | — |
| | **Rust M1 (ST)** | **`6.744,9 ms` (`6,7 s`)** | **`37,2×`** | **`3 / 4`** | 1 | `7` *(0 geometrisch)* | — | — | `4 / 4` |
| | **Rust M3 E2E (`route_wall_ms`)** | **`16.770,6 ms` (`16,8 s`)** | **`14,9×`** | `2 / 4` | **2** | **`2`** *(0 geometrisch)* | — | — | **`4 / 4`** |
| | **Rust M3 DSN-Only (ohne `--meta`)** | **`17.253,2 ms` (`17,3 s`)** | **`14,5×`** | `1 / 4` | 4 | `9` *(1 Edge)* | — | — | — |

---

## 2. Was in M3 + E2E erreicht wurde

1. **Standalone-DSN-Only-Parität massiv verbessert (`crates/grid-core/src/ir.rs`):**
   - KiCad 10 exportiert Copper-Pour-Only-Rule-Areas (z. B. unter `U1` auf `crabby_face`) als generische `(keepout ...)`-Polygone und `RoundRect`-Padstacks mit Suffix `_um_0.000000_0`. Durch aktives Pad-Filtering und den erweiterten `RoundRect`-Parser sprang `crabby_face` im reinen DSN-Only-Modus (ohne `--meta`) von **`120 / 138`** auf **`138 / 138` Tasks** (`0` unconnected, `1` `starved_thermal`, `220,9 ms`).
   - `tier1_2layer` erreicht auch im reinen DSN-Only-Modus **`CP=True` (`0` unconn, `0` DRC, `210,9 ms`, `elim2l=2`)**.
   - Hinweis für `crabby_1s` DSN-Only: `copper_edge_clearance: 1` (`0,45 mm` vs. `0,50 mm`) entsteht, weil die DSN-Spezifikation keine Edge-Clearance enthält — mit `--edge-clearance-um 500` ist dies direkt behebbar.

2. **Externe M3 Policy API (`crates/policy-api`) & MLX-LoRA-Sidecar (`scripts/mlx_policy_sidecar.py`):**
   - Implementiert das Schema `policy.v1` mit striktem Bounds-/Schema-Validator, board-adaptiver `HeuristicPolicy` (unterscheidet 2L, Uniform-Plane-4L+ und Split-Plane-4L/6L+), `SidecarPolicy` (HTTP/1.1 für `/policy` und OpenAI-kompatibles `/v1/chat/completions` für `mlx_lm.server`) mit atomarem Fallback auf `HeuristicPolicy` sowie `--export-trace <jsonl>` für synthetische LoRA-Trainingsdaten.
   - **Verifikation (Test 3):**
     - Live-Sidecar (`--mode heuristic --port 18787`): **`provider=sidecar_heuristic`, `fallback=None`, `arm=split_m1_fast`, `214,7 ms`**.
     - Unerreichbarer Sidecar: sauberer atomarer Fallback **`provider=heuristic`, `fallback=connect 127.0.0.1:18787: Connection refused`, `196,4 ms`**.
     - MLX-LoRA-Dataset-Export (`--prepare-lora-dataset`): **`train.jsonl` und `valid.jsonl`** erfolgreich erzeugt (`Wrote 1 train and 1 valid examples`).

3. **Echter Drop-In-Ersatz für Freerouting in KiCad 10 (CLI + E2E-Wrapper + Action Plugin):**
   - Installiert über [install_macos.sh](file:///Users/tobi/.t3/projects/kicad-alternative-router/integrations/kicad/install_macos.sh):
     - `~/.local/bin/kicad-router` (Freerouting-CLI-Flags `-de`, `-do`, `-dr`, `-mp`, `-mt`, `--router.autorouter.max_passes=...`, `--gui.enabled=false`).
     - `~/.local/bin/kicad-route-pcb` (Ein-Befehl-Workflow `.kicad_pcb → geroutete .kicad_pcb` inkl. `.kicad_pro`/`.kicad_dru`, Zone-Refill und KiCad-DRC; Default schreibt `<stem>_routed.kicad_pcb` und überschreibt das Original nie ohne `--in-place`).
     - `~/Documents/KiCad/10.0/scripting/plugins/kicad_alt_router_plugin.py` (KiCad 10 PCB Editor Action Plugin unter **Tools → External Plugins → KiCad Alternative Router (Rust+Metal)**).
   - **Verifikation (Test 4 — KiCad 10 Plugin headless unter KiCad-Python `pcbnew`):** `crabby_face/orig.kicad_pcb` (Kopie) in **`1.841,5 ms`**, `arm=split_m1_fast`, **`unconn=0, errors=0, clean_pass=True`**.
   - **Wichtiger Praxis-Fix (Locked Tracks):** `crabby_face/orig.kicad_pcb` enthält `297`, `bunny_mainboard/orig.kicad_pcb` `1.760` `(locked yes)`-Einträge. Deshalb strippen `kicad-route-pcb` und das Plugin standardmäßig alle existierenden Tracks/Vias (`strip_all=True`, `--keep-locked` opt-in mit Warnung), damit keine neuen Routen über gelockte Alt-Leiterbahnen importiert werden.

4. **Automatisierte Tests (`cargo test --workspace`):**
   - `drc-check` (1/1), `dsn-ses-io` (4/4 + **Gate 4A `0 nm`** Pad-Präzision über alle 1.106 benannten Pads), `grid-core` (2/2 inkl. KiCad-10-`RoundRect`- und Keepout-Filter-Test), `policy-api` (3/3 inkl. Validator & Mock-Sidecar-Fallback), `router-metal` (1/1 exakte CPU-Dijkstra-Parität `0/960` & `0/3.072`).

---

## 3. Ehrliche Rest-Einschränkungen & nächste Optimierungen

- **Portfolio-Latenz vs. Single-Thread M1:** M3 führt `3–4` parallele Arms aus (`portfolio_3_cpu` / `portfolio_4_cpu`), um `estimated_thermal_risk` und `unrouted` zu minimieren (`14,9×` aggregierter Speedup vs. Freerouting). Auf `bunny_mainboard` blieb M1 Single-Thread (`3,89 s`, `CP=True`, `0` unconn) schneller und vollständiger als M3 (`8,44 s`, `2` unconn, `0` DRC), weil der zusätzliche `cur_plane_mult`-Unterschied in Phase C und die Tie-Break-Wahl auf `m1_critical_first` zu `2` offenen Verbindungen führten. Mit `--portfolio 1 --threads 1` lässt sich der schlanke Single-Thread-Pfad jederzeit nutzen.
- **6-Lagen `crabby_1s`:** **`0` unconnected Items** und **`0` geometrische DRC-Fehler** (`stitch_vias_added=2`, `/3V3_LOGIC`-Zone-Split und `J4:2 /VBAT_IN` behoben!) — verbleibend sind lediglich **`2` `starved_thermal`** (gegenüber `8` DRC-Fehlern + `20` unconn bei Freerouting und `7` `starved_thermal` + `1` unconn in M1).
- **Noch nicht unterstützt (Post-MVP laut [ADR-001.md](file:///Users/tobi/.t3/projects/kicad-alternative-router/docs/ADR-001.md)):** Inkrementelles Weiterrouten um bestehende/gelockte Leiterbahnen als harte Hindernisse, Differential-Pairs & Length-Matching/Meander, Blind-/Buried-Vias sowie automatische `2L`-Via-Reduktion auf Freerouting-Niveau (`28–29` vs. `12` Vias auf `tier1_2layer`).
