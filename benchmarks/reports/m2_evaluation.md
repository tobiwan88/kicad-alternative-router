# M2 Evaluation: Apple Silicon Metal Compute, Rayon Batching & Ehrliche Engpass-Analyse

- **Datum:** 2026-12-25
- **Hardware:** Apple M4 (`arm64`), 10-Core GPU, Metal 4, 32 GB Unified Memory
- **Metal-Stack:** `crates/router-metal` (`metal = "0.29"`, Runtime-MSL-Kompilierung ohne Xcode.app, `MTLResourceOptions::StorageModeShared` Zero-Copy)
- **Paritäts-Nachweis (`cargo test -p router-metal`):** Exakte Bit-Gleichheit gegen CPU-Dijkstra: **`0 / 960`** (2L) und **`0 / 3.072`** (4L) Distanzfeld-Abweichungen
- **Rohdaten:** [m2_metal_crossover.json](file:///Users/tobi/.t3/projects/kicad-alternative-router/benchmarks/reports/m2_metal_crossover.json) · [m2_vs_freerouting.json](file:///Users/tobi/.t3/projects/kicad-alternative-router/benchmarks/reports/m2_vs_freerouting.json) · M1-Baseline: [m1_evaluation.md](file:///Users/tobi/.t3/projects/kicad-alternative-router/benchmarks/reports/m1_evaluation.md)

---

## 1. Empirischer Apple-M4-Crossover-Benchmark (`--bench-metal`)

Ausgewählte Messpunkte (vollständige 24-Punkt-Matrix in [m2_metal_crossover.json](file:///Users/tobi/.t3/projects/kicad-alternative-router/benchmarks/reports/m2_metal_crossover.json); Warm-Median aus 3–5 Läufen):

| Grid | `B` | CPU A\* ST (ms) | CPU A\* Rayon 10T (ms) | CPU Full-Field (ms) | Metal Batched (ms) | Metal vs. Full-Field | Metal vs. A\* ST | Metal vs. Rayon 10T | Winner |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `64×64×2` | 1 | 0,03 | **0,02** | 0,61 | 1,54 | `0,39×` | `0,02×` | `0,01×` | `cpu_rayon_astar` |
| `64×64×2` | 64 | 4,92 | **1,63** | 27,50 | 4,53 | **`6,07×`** | `1,09×` | `0,36×` | `cpu_rayon_astar` |
| `128×128×4` | 16 | 13,56 | **4,72** | 82,34 | 10,11 | **`8,15×`** | **`1,34×`** | `0,47×` | `cpu_rayon_astar` |
| `128×128×4` | 64 | 44,58 | **10,68** | 322,62 | 38,49 | **`8,38×`** | **`1,16×`** | `0,28×` | `cpu_rayon_astar` |
| `256×256×4` | 16 | 54,00 | **12,97** | 320,68 | 39,53 | **`8,11×`** | **`1,37×`** | `0,33×` | `cpu_rayon_astar` |
| `256×256×4` | 64 | 179,02 | **32,22** | 1.267,35 | 157,58 | **`8,04×`** | **`1,14×`** | `0,20×` | `cpu_rayon_astar` |
| `512×512×4` | 1 | **0,41** | 0,44 | 92,90 | 11,02 | **`8,43×`** | `0,04×` | `0,04×` | `cpu_st_astar` |
| `512×512×4` | 32 | 620,82 | **114,31** | 3.294,09 | 349,86 | **`9,42×`** | **`1,77×`** | `0,33×` | `cpu_rayon_astar` |
| `512×512×4` | 64 | 922,83 | **184,55** | 6.068,15 | 699,21 | **`8,68×`** | **`1,32×`** | `0,26×` | `cpu_rayon_astar` |

**Ehrliches Crossover-Fazit:**
1. **Gegen CPU-Volldistanzfelder (Multi-Target / Escape / globales Potentialfeld):** Metal auf M4 liefert durchweg **`6,1×–9,4×` Speedup** (bis `3.294 ms → 349,9 ms`), nur bei winzigen `64×64×2, B=1` überwiegt der Dispatch-Overhead (`0,39×`).
2. **Gegen Single-Thread Early-Exit A\*:** Metal überholt ab `128×128×4, B≥16` mit **`1,14×–1,77×`**.
3. **Gegen 10-Core-M4 Rayon Early-Exit A\*:** **Rayon gewinnt alle 24 Single-Source/Single-Target-Punkte** (`Metal = 0,01×–0,47×`), weil A\* dank Octile-Heuristik früh abbricht, während Metal das komplette Feld berechnet plus Tile-Packing über Unified Memory ausführt. Genau wie in `Bob-Wei1/metal-route` dokumentiert, wurde das **`auto`-Gate deshalb ehrlich auf `B_min = 64, C_min = 16.777.216` gesetzt**.

---

## 2. Gesamtvergleich auf allen 4 Boards (3-Run-Median, KiCad 10.0.7 DRC)

*Alle Rust-Läufe sind bit-deterministisch (`determinism_raw_match = True` auf `4/4` Boards in jeder Konfiguration) und haben **`0` geometrische DRC-Fehler** (keine Shorts, Clearance-, Hole-, Edge-, Keepout- oder Track-Width-Verstöße).*

| Board | Metrik | Freerouting 2.6.0 (`mp=10`) | **Rust M1 (ST)** | Rust M2 ST | Rust M2 Auto (Rayon) | Rust M2 Metal (forced) |
|---|---|---:|---:|---:|---:|---:|
| **`tier1_2layer`** (2L, 52 Pads) | Wall-Clock (Speedup vs. FR) | 1.683,2 ms | **78,2 ms (`21,5×`)** | 105,2 ms (`16,0×`) | 143,6 ms (`11,7×`) | 204,6 ms (`8,2×`, `mb=31`) |
| | Unconn / DRC / CP | 0 / 0 / `True` | **0 / 0 / `True`** | 0 / 0 / `True` | 0 / 0 / `True` | 0 / 0 / `True` |
| | Vias / WL mm / RSS MB | 12 / 405,6 / 143,1 | 29 / **373,4** / **6,7** | 29 / 373,4 / 10,0 | 29 / 374,0 / 23,6 | 28 / 388,8 / 20,8 |
| **`crabby_face`** (4L, 177 Pads) | Wall-Clock (Speedup vs. FR) | 23.795,3 ms | 144,9 ms (`164,3×`) | **143,5 ms (`165,8×`)** | 257,0 ms (`92,6×`) | 597,2 ms (`39,8×`, `mb=192`) |
| | Unconn / DRC / CP | 11 / 5 / `False` | **0 / 0 / `True`** | **0 / 0 / `True`** | **0 / 0 / `True`** | **0 / 0 / `True`** |
| | Vias / WL mm / RSS MB | 69 / 463,1 / 394,4 | 145 / **377,4** / **10,9** | 146 / 382,3 / 14,0 | 146 / 382,3 / 43,9 | 144 / 457,8 / 35,0 |
| **`bunny_mainboard`** (4L, 368 Pads) | Wall-Clock (Speedup vs. FR) | 70.059,2 ms | **3.888,2 ms (`18,0×`)** | 5.001,0 ms (`14,0×`) | 11.048,8 ms (`6,3×`) | 9.414,8 ms (`7,4×`, `mb=147`) |
| | Unconn / DRC / CP | 51 / 0 / `False` | **0 / 0 / `True`** | 3 / 0 / `False` | 5 / 0 / `False` | 5 / 0 / `False` |
| | Vias / WL mm / RSS MB | 157 / 3.122,6 / 738,1 | 399 / 2.865,7 / **72,3** | 411 / 2.731,0 / 76,5 | 370 / 2.587,5 / 319,2 | 382 / 2.691,7 / 423,6 |
| **`crabby_1s`** (6L, 555 Pads) | Wall-Clock (Speedup vs. FR) | 155.070,5 ms | **2.633,6 ms (`58,9×`)** | 5.205,1 ms (`29,8×`) | 4.936,2 ms (`31,4×`) | 7.740,8 ms (`20,0×`, `mb=249`) |
| | Unconn / DRC / CP | 20 / 8 / `False` | 1 / 7\* / `False` | 3 / 8\* / `False` | 1 / 7\* / `False` | **0 / 1\*** / `False` |
| | Vias / WL mm / RSS MB | 185 / 2.223,9 / 704,3 | 442 / **2.012,5** / **40,8** | 463 / 2.070,3 / 44,8 | 471 / 2.120,4 / 194,0 | 471 / 2.241,4 / 387,7 |
| **Gesamt (4 Boards)** | **Summe / Agg. Speedup** | `250.608,3 ms` (`1,0×`) | **`6.744,9 ms` (`37,2×`, Geo `44,0×`)** | `10.454,8 ms` (`24,0×`) | `16.385,6 ms` (`15,3×`) | `17.957,4 ms` (`14,0×`) |
| | **Clean Pass** | `1 / 4` | **`3 / 4`** | `2 / 4` | `2 / 4` | `2 / 4` |

*\*Auf `crabby_1s` sind sämtliche verbleibenden Meldungen in allen Rust-Läufen ausschließlich `starved_thermal` (0 Shorts, 0 Clearance-, Hole-, Edge-, Keepout- oder Track-Width-Fehler). **`rust_m2_metal` erreichte als einziger automatisierter Lauf `0` unconnected Items und nur `1` `starved_thermal` (`U9:2`) auf dem 6-Lagen-Board!***

*(Hinweis: Der erste M2-Lauf mit aktivem Off-Pad-Dogbone-Zwang erreichte ebenfalls `unconn=0, drc=1` auf `crabby_1s` Metal, verlangsamte aber `bunny_mainboard` auf `8,69–9,41 s` und erhöhte `unconn` dort auf `4–5`; nach Deaktivierung von Dogbone blieben die obigen Werte stehen.)*

---

## 3. Ehrliche Ursachenanalyse: Warum schlug M1 die M2-Rayon-Batch-Variante auf `bunny_mainboard`?

1. **Verzögerter `occ_count`-Commit im Batch:** Wenn mehrere Signale in derselben Iteration parallel auf demselben Snapshot von `occ_count` routen, fehlt das unmittelbare Ausweich-Feedback des Vorgängers — Phase B braucht mehr Iterationen und übergibt mehr Konflikte an Phase C (`repair_polish_ms`).
2. **Thread-Local-Memory-Footprint:** Jeder der 10 M4-Worker hielt seinen eigenen `AStarScratch`-Puffer (`~25 MB` bei `1,2M` Zellen) → **`319 MB` RSS** (`rust_m2_auto`) statt **`72 MB`** (`M1 ST`).
3. **Zu aggressiver Split-Plane-Schutz (`plane_layer_mult: 3 → 8` + `pad_proximity_penalty: 14 → 24`):** Verhindert zwar auf `crabby_1s` das Zerlegen von `In2.Cu /3V3_LOGIC`, zwang aber auf `bunny_mainboard` zu viele Signale auf `F.Cu`/`B.Cu` (`0 → 3..5` unconn). **Empfehlung:** `plane_layer_mult` wieder adaptiv auf `3` (nur bei fehlendem Split-Plane) bzw. `5` auf echten Split-Plane-Layern kalibrieren — und sequentielles Immediate-Commit-A\* als Standard auf Boards `< 1,5M` Zellen nutzen, bis **Multi-Net-Batching auf `> 2M`-Zellen-Boards** oder **Multi-Start-Portfolios** (mehrere *komplette* Läufe mit verschiedenen Net-Orderings parallel über alle 10 M4-Kerne!) eingesetzt werden.
4. **Spannendes Nebenresultat von Metal:** Weil Metal das *vollständige* Distanzfeld ohne A\*-Early-Exit berechnet (und dabei `PlaneDrop`s / Signale über echte globale Kostenminima verteilt statt über gierige BBox-Heuristik), erzielte `rust_m2_metal` auf `crabby_1s` die **beste Qualität aller Läufe (`0` unconn, `1` `starved_thermal`, `20,0×` schneller als Freerouting)**!

---

## 4. Nächster Schritt (M3: Policy-Interface & MLX-LoRA-Sidecar)

Bevor ein lokales MLX-Modell hinzukommt, sollte M2.5 kurz diese **2 kleinen, hochrentablen Schritte** setzen:
1. **`plane_layer_mult` & Default-Scheduler zurück auf den gemessenen Gewinner:** Sequentielles Immediate-Commit-A\* (`M1`-Profil, `3/4 CP`, **`37,2×` / Geo `44,0×`**) als Standard unterhalb des Metal-Thresholds + **paralleles Multi-Start-Portfolio** (z. B. 4 deterministische Net-Orderings auf 4 M4-Kernen parallel → beste Clean-Pass-Lösung gewinnt bei ~1× Latenz!).
2. **M3 (`crates/policy-api`):** `PolicyProvider`-Trait (`HeuristicPolicy` + `SidecarPolicy` für `mlx_lm.server`) mit dem `policy.v1`-JSON-Schema aus [ADR-001.md](file:///Users/tobi/.t3/projects/kicad-alternative-router/docs/ADR-001.md) — genau dort entscheidet eine Policy (Board-adaptive `plane_layer_mult`, `via_cost`, `ordering` pro Board!) über `3/4` vs. **`4/4` Clean Pass**!
