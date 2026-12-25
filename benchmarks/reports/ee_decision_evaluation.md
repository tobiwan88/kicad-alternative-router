# Experienced-EE Routing Evaluation & Decision API (`routing_decision.v1`)

**Datum:** 2026-12-25  
**Vergleich:** *Original (`orig.kicad_pcb`, bestehendes Layout)* vs. *Freerouting `v2.6.0` (`--router.autorouter.max_passes=10`)* vs. *Unser v2-Router (`kicad-route-pcb`, nach Astra+Opus-Hardening)*  
**Decision API:** [routing_decision_api.py](file:///Users/tobi/.t3/projects/kicad-alternative-router/scripts/routing_decision_api.py) (CLI `--compare-suite` + HTTP-Server `--serve 127.0.0.1:8788`)  
**Rohdaten:** [ee_decision_results.json](file:///Users/tobi/.t3/projects/kicad-alternative-router/benchmarks/reports/ee_decision_results.json)  
**Hinweis:** Alle Messungen liefen lesend auf Kopien in Temp-Verzeichnissen mit KiCad `10.0.7` (`--refill-zones --severity-all` + geometrischer Drill-Overlap-Scan); keine Original-Boards wurden verändert.

---

## 1. Recherchierte Fragen eines erfahrenen Hardware-Ingenieurs (0–10 Rubrik)

Basierend auf den Design-Review-Checklisten von **Rick Hartley** (Return-Path & Reference Planes), **Eric Bogatin** (Signal/Power Integrity, Vias & 3W-Crosstalk), **Robert Feranec** (praktisches Layout, Debug & Bring-Up) sowie **IPC-2221 / JLCPCB DFM/DFA**:

| Säule | Gewicht | Leitfrage eines Experienced EE | Messgrößen in `routing_decision_api.py` |
|---|---:|---|---|
| **Q1** Electrical Completeness & Hard DRC Sign-Off | **25 %** | Sind 100 % verbunden, 0 geometrische DRC-Fehler und 0 Bohrungs-Überlappungen? | `unconnected_count`, `geometric_drc_errors`, `starved_thermal_errors`, `overlapping_drills`, `hole_warnings` *(Hard-Cap `<= 3.5` bei Shorts/Overlaps, `<= 2.5` bei `> 10` unconn)* |
| **Q2** Return-Path & Reference Plane Integrity *(Hartley)* | **20 %** | Bleiben GND/Power-Innenlagen unzerschnitten, oder kreuzen Fremdleiterbahnen? | `inner_plane_foreign_segs`, `inner_plane_foreign_pct`, `outer_signal_share_pct`, `gnd_unconnected` *(auf 2L: Balance & Orthogonalität)* |
| **Q3** Via Discipline & Via-in-Pad *(Bogatin / DFA)* | **15 %** | Ist die Signal-Via-Dichte moderat, ohne Dangling-Vias und ohne unzulässige Via-in-SMD-Pads? | `signal_vias_per_airwire` (getrennt von `power_gnd_vias`!), `via_in_smd_pad_count`, `dangling_vias`, `dangling_tracks` |
| **Q4** Topology, Efficiency & 3W Crosstalk *(Bogatin / Feranec)* | **15 %** | Sind Signalwege kompakt (MST-Detour), ohne Mini-Stubs und mit wenig 3W-Übersprechen? | `detour_ratio_signal`, `parallel_3w_violation_mm`, `tiny_stub_segs` |
| **Q5** Manufacturing & Assembly Yield *(DFM / DFA)* | **15 %** | Keine Säurefallen (`< 85°`), `starved_thermal`, Edge-Fehler oder Doppel-Segmente? | `acute_angle_count`, `starved_thermal_errors`, `edge_clearance_errors`, `duplicate_overlap_segs` |
| **Q6** Power Distribution & Iteration Agility *(Hartley / Workflow)* | **10 %** | Sind Power-Netze breiter/vollständig angebunden und erlaubt der Router schnelle Iterationen? | `power_width_ratio`, `power_unconnected`, `wall_clock_s`, `speedup_vs_freerouting` |

**Hard-Cap:** Bei `overlapping_drills > 0` oder `geometric_drc_errors > 0` wird `overall_score <= 5.5` gedeckelt (*„Blocked / Do Not Fab“* oder *„Needs Targeted Rework“*).

---

## 2. Gesamt-Scoreboard (0–10)

### Durchschnitt über die Suite

| Kandidat | Boards | Ø Gesamt | Q1 DRC | Q2 Plane | Q3 Vias | Q4 SI/3W | Q5 DFM | Q6 Pwr/Agil | Laufzeit (4B) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **Freerouting `v2.6.0`** | 4 | **6.20 / 10** | 3.12 | 4.61 | **9.90** | **9.37** | **8.11** | 3.90 | 250.61 s |
| **Unser v2-Router** | 4 | **8.01 / 10** | **9.06** | **8.42** | 5.45 | 9.22 | 7.18 | **7.88** | **17.33 s (14.5×)** |
| **Original (bestehend)** | 3 | **8.65 / 10** | **10.00** | **9.03** | 7.75 | 9.34 | 6.12 | 8.67 | manuell |

*Fairness-Hinweis zu `bunny_mainboard` Freerouting:* `Q2 = 0.00` entstand dort durch unverbundene GND-Verbindungen bei `51` offenen Airwires; `inner_plane_foreign_pct` lag bei `0.0 %`, weil diese Netze ungeroutet blieben.

### Einzelbewertung pro Board & Decision-API-Urteil

| Board | Kandidat | Score | Grad | Unconn | Geo / Th DRC | Ovlp | Plane-Cut | Sig-Vias (/aw) | VIP | WL (mm) | 3W (mm) | Acute | Dup | Wall | Entscheidung |
|---|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| **`tier1_2layer`** (2L) | FR `v2.6.0` | **9.41** | Sign-Off | 0 | 0 / 0 | 0 | 0.0 % | 10 (0.25) | **0** | 405.6 | 11.2 | **0** | 0 | 1.68 s | — |
| | **Unser v2** | **8.96** | Sign-Off | 0 | 0 / 0 | 0 | 0.0 % | 26 (0.65) | 15 | **369.2** | **5.5** | 5 | 0 | **0.19 s (8.6×)** | vs FR: **`HYBRID_INCREMENTAL` (−0.45)** |
| **`crabby_face`** (4L) | Original | **9.18** | Sign-Off | 0 | 0 / 0 | 0 | 0.0 % | 23 (0.17) | **0** | 560.6 | 9.4 | 22 | 2 | manuell | — |
| | FR `v2.6.0` | **7.02** | Draft* | 11 | 0 / 5 | 0 | 0.0 % | 16 (0.12) | **0** | 463.1 | 14.8 | **1** | 0 | 23.80 s | — |
| | **Unser v2** | **8.88** | Sign-Off | **0** | **0 / 0** | **0** | 2.68 % | 31 (0.23) | 47 | **416.3** | **5.6** | 8 | **0** | **0.23 s (103.9×)** | vs FR: **`ADOPT_NEW` (+1.86)** · vs Orig: **`ADOPT_NEW` (−0.30)** |
| **`bunny_mainboard`** (4L) | Original | **8.36** | Draft | 0 | 0 / 0 | 0 | 9.95 % | 273 (1.14) | **0** | 3072.9 | 474.6 | 10 | 6 | manuell | — |
| | FR `v2.6.0` | **4.42** | Blocked* | 51 | 0 / 0 | 0 | 0.0 % | 107 (0.45) | **0** | 3122.6 | 499.8 | **7** | 0 | 70.06 s | — |
| | **Unser v2** | **7.12** | Draft | 4 | 0 / 0 | **0** | **2.25 %** | 303 (1.26) | 122 | **2682.8** | **69.1** | 28 | **0** | **9.38 s (7.5×)** | vs FR: **`ADOPT_NEW` (+2.70)** · vs Orig: **`KEEP_OLD` (−1.24)** |
| **`crabby_1s`** (6L) | Original | **8.42** | Draft | 0 | 0 / 0 | 0 | 0.0 % | 193 (0.49) | 46 | 2573.4 | 135.6 | 42 | 11 | manuell | — |
| | FR `v2.6.0` | **3.95** | Blocked* | 20 | 3 / 5 | 0 | 63.17 % | 120 (0.30) | **0** | 2223.9 | 79.8 | **7** | 0 | 155.07 s | — |
| | **Unser v2** | **7.08** | Draft | 2 | **0** / 3 | **0** | 7.28 % | 285 (0.72) | 120 | **2191.6** | 98.8 | 35 | **0** | **7.53 s (20.6×)** | vs FR: **`ADOPT_NEW` (+3.13)** · vs Orig: **`HYBRID_INCREMENTAL` (−1.34)** |

*\*Hard-Cap ausgelöst (`unconn > 10` oder geometrische DRC-Fehler).*

---

## 3. Echte Stärken & Schwächen (Senior-EE-Fazit)

### Wo unser v2-Router klar gewinnt
1. **Gegen Freerouting `v2.6.0` (3× `ADOPT_NEW`, +1.81 Ø):** **`14.5×`** schneller (`17.33 s` vs `250.61 s`, bis **`103.9×`** auf `crabby_face`), **`6`** statt **`82`** offene Verbindungen, **`0`** geometrische DRC-Fehler, **`0`** Bohrungs-Überlappungen und **`7.28 %`** statt **`63.17 %`** zerschnittene Innenlage auf `crabby_1s`.
2. **Sogar gegen die manuell/final vorliegenden Originale:**
   - **DFM-Sauberkeit (`Q5`):** **7.18 vs. 6.12** — **0 Duplicate-Overlaps** (Originale hatten `2`/`6`/`11`!) und weniger spitze Winkel auf `crabby_face` (`8` vs `22`) und `crabby_1s` (`35` vs `42`).
   - **3W-Crosstalk & Drahtlänge (`bunny_mainboard`):** **`69.1 mm`** vs `474.6 mm` (Orig) / `499.8 mm` (FR) — **~7× geringeres 3W-Übersprechrisiko** und **~390 mm kürzer** als Original.
   - **Innenlagen-Disziplin (`bunny_mainboard`):** **`2.25 %`** Fremdkupfer auf der Innenlage vs **`9.95 %`** im Original.

### Die 2 größten Hebel bis **9.0+ / 10** (echte Lücke zu `orig` & FR)
1. **Via-in-SMD-Pad eliminieren (`Q3`: `5.45` vs FR `9.90`, Orig `7.75`):** `15 / 47 / 122 / 120` Vias sitzen direkt in SMD-Pads (Lot-Absaugung beim Reflow ohne gefüllte/überkappte Vias nach IPC-4761 Type VII). Ein harter Dogbone-Radius beim Verlegen (nicht nur späterer Polish) hebt unseren Schnitt allein um **~+0.6 bis +0.8 Punkte**!
2. **Spitze Winkel (`< 85°`, `Q5`):** `5 / 8 / 28 / 35` Säurefallen vs. FR `0 / 1 / 7 / 7` — ein lokaler Post-Route-Corner-Miter-Pass würde `Q5` deutlich über `8.5` bringen.

---

## 4. Nutzung der Decision API (CLI & HTTP)

```bash
# Batch-Vergleich
python3 scripts/routing_decision_api.py --compare-suite benchmarks/runs/ee_decision/suite.json --out-json benchmarks/reports/ee_decision_results.json

# Lokaler HTTP-Endpunkt (getestet: GET /health -> ok, POST /v1/compare -> ADOPT_NEW 7.02 -> 8.88)
python3 scripts/routing_decision_api.py --serve 127.0.0.1:8788
```
- `GET /health` → Status, Schema-Version (`routing_decision.v1`) & die 6 EE-Leitfragen
- `POST /v1/evaluate` → `{ "pcb_path": "...", "wall_clock_s": 0.23 }` → vollständige Q1–Q6-Bewertung (`0–10`)
- `POST /v1/compare` → `{ "old_pcb": "...", "new_pcb": "...", "old_wall_clock_s": 23.8, "new_wall_clock_s": 0.23 }` → `ADOPT_NEW | HYBRID_INCREMENTAL | KEEP_OLD | BLOCKED` mit `wins`, `regressions`, `blockers`, `recommended_action`
