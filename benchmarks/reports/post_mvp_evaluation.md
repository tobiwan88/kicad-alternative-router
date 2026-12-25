# Post-MVP Verification & Review Hardening (v2 — nach Astra + Opus Review)

**Datum:** 2026-12-25  
**Lizenz:** Clean-room `MIT OR Apache-2.0` (kein GPL-3.0-Code)  
**Umgebung:** Apple Silicon M4, KiCad `10.0.7` (`kicad-cli`, `--refill-zones --severity-all` + unabhängige geometrische Bohrungs-Überlappungsprüfung)  
**Reviews:** `gpt-6.3-astra` (`reasoningEffort=high`) & `claude-opus-5-6` (`effort=high`)  
**Rohdaten:** [post_mvp_results.json](file:///Users/tobi/.t3/projects/kicad-alternative-router/benchmarks/reports/post_mvp_results.json)

---

## 1. v2-E2E-Scoreboard (alle Boards mit `err=0, hole_w=0, ovlp=0, cv=0, spf=0`)

| Test | Board / Modus | Route (ms) | Core (ms) | Tasks (skip) | Vias | WL (mm) | Unconn | DRC Err | Hole W | Ovlp Drills | CP |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| **A1** | `crabby_face` (`--incremental`, 50 % Nets) | 249.0 | 242.8 | 80/85 (53) | 121 | 498.870 | 0 | 0 | 0 | **0** | **True** |
| **A2** | `crabby_face` (`--keep-locked`, Kopie `orig`) | 382.2 | 375.8 | 50/56 (82) | 122 | 573.873 | 3 | 0 | 0 | **0** | False |
| **B1** | `crabby_face` (`--constraints`, strikt `adj_ref=/GND`) | 1705.9 | — | — | 99 | 270.284 | 14 | 0 | 0 | **0** | False |
| **B2** | `crabby_face` (`--constraints`, machbar ohne `B.Cu`-Bann) | 393.9 | — | — | 116 | 382.498 | 4 | 0 | 0 | **0** | False |
| **C** | Synthetisches 4L `7628` High-Speed | 47.1 | 40.9 | 5/5 (0) | 0 | 234.323 | 0 | 0 | 0 | **0** | **True** |
| **D1** | Regression `tier1_2layer` (Default) | 194.8 | 189.2 | 40/40 (0) | 29 | 369.198 | 0 | 0 | 0 | **0** | **True** |
| **D2** | Regression `crabby_face` (Default) | 228.8 | 222.8 | 134/138 (0) | 129 | 416.251 | 0 | 0 | 0 | **0** | **True** |

*Hinweise zu ehrlichen Ergebnissen:*
- **Vor dem Review** enthielten die gespeicherten Boards laut Astra-Scan **5 (A1), 4 (A2), 10 (B) und 10 (D2)** überlappende Same-Net-Bohrungen (bis `0.1882 mm` Überlappung in A2!). Nach dem Fix: **0 auf allen Boards und 0 KiCad-`hole_to_hole`-Warnings**.
- **A2 (`unconn=3`):** Drei enge Stellen in `orig.kicad_pcb` (`SCL_1V8`, `3V0` an `J2.9/11`, `SDA_O` an `J2.19`) wurden früher nur durch überlappende Bohrungen neben gesperrten Vias verbunden; jetzt bleiben sie sauber offen statt physisch kaputt.
- **B1 (`unconn=14`, `i2c_bus.met=False`):** Alle 14 offenen Items liegen auf `B.Cu`, weil `require_adjacent_ref_plane: "/GND"` (`In1.Cu`) `B.Cu` hart sperrt; `i2c_bus` (`0.0 mm`) meldet korrekt `met=False`.
- **B2 (`/SCL = 26.724 mm`):** Deduplizierte Länge stimmt auf `0.0001 mm` mit Astras unabhängiger Neuberechnung (`26.7241 mm`) überein; `/SDA` wurde per `2` Mäandern von `23.179 → 26.724 mm` gematcht (`skew=0.0 mm, met=True`); `C1`/`C2`-Impedanzen ehrlich als `verified=False, status="uncoupled_fallback"` markiert.
- **C (`47.1 ms`):** Alle 3 Impedanz-Lösungen `verified=True, status="verified"` (`CLK 50 Ω → 49.94 Ω`, `USB 90 Ω → 89.97 Ω`, `skew=0.046 mm`), `data_bus D0..D3` `skew=0.002 mm` (`D2`: 5 statt 10 Mäander).

---

## 2. Adversariale E2E-Tests & Safety-Gates

| Test | Geprüfter Review-Bug | Ergebnis |
|---|---|---|
| `dp3pad` (3-Pad Diff-Pair, USB-C/ESD) | 3. Pad still gedroppt | **`tasks=2/2`, `coupled=True`, `vias=2`, `unconn=0, err=0, ovlp=0, CP=True`** |
| `dp_bcu` (SMD `F.Cu` → `preferred: [B.Cu]`) | Offener Kreis mit falschem `coupled=True` | **`coupled=True`, `vias=4` (Boundary-Vias!), `unconn=0, err=0, ovlp=0, CP=True`** |
| `hv3mm` (1.5 mm Abstand, `clearance_um=3000`) | 2 mm Spatial-Bucket verpasst HV-Clearance | **`unconn=2, err=0, ovlp=0`** (weicht nicht aus, mogelt nicht!) |
| `hv3mm_ok` (7.0 mm Abstand, `clearance_um=3000`) | Feasible HV-Clearance | **`unconn=0, err=0, ovlp=0, CP=True`** (`41.0 ms`) |
| `ml_keepout` (Multi-Layer-Keepout, `--meta`) | `GetLayer() == -1` verschluckt Keepout | **`wl=33.397 mm` (sauberer Umweg), `unconn=0, err=0, ovlp=0, CP=True`** |
| `mv0` (`max_vias: 0`) | Nur Kosten-Hint statt harte Sperre | **`vias=0, wl=30.018 mm, unconn=0, err=0, ovlp=0, CP=True`** |
| `bcu_only` (`allowed_layers: [B.Cu]` auf `F.Cu`-Pads) | Route mogelt sich auf `F.Cu` | **`unconn=1, err=0, cv=0`** (kein unerlaubtes Durchrouten) |
| `-o == input.kicad_pcb` | Stilles Überschreiben ohne `--in-place` | **PASS (`rc=1`, Original unberührt)** |
| Headless KiCad-10-Plugin (ungültiges JSON) | Live-Board vor Router-Lauf gelöscht | **PASS (`485==485` Tracks erhalten)** |
| Headless KiCad-10-Plugin (`tier1_2layer`) | Fehlender `constraint_report` / Sidecars | **PASS (`CP=True, ovlp=0, elapsed=1367.33 ms`)** |

---

## 3. Matrix der behobenen Astra- & Opus-Befunde

| Kategorie | Befund | Umsetzung | Verifikation |
|---|---|---|---|
| **P0** | Same-Net-Drill-Kollisionen | [drc-check/src/lib.rs](file:///Users/tobi/.t3/projects/kicad-alternative-router/crates/drc-check/src/lib.rs), [router-cpu/src/lib.rs](file:///Users/tobi/.t3/projects/kicad-alternative-router/crates/router-cpu/src/lib.rs) (net-unabhängiges H2H, Koinzidenz-Reuse `<= 1 µm`, Pair-Checks in `try_commit_geometry`) | `rejects_same_net_overlapping_drills_and_allows_coincident_reuse`, `ovlp=0` auf allen 7 Boards |
| **P0** | Destruktives Plugin & fehlende Wrapper-Transaktion | [kicad_route_e2e.py](file:///Users/tobi/.t3/projects/kicad-alternative-router/scripts/kicad_route_e2e.py), [kicad_alt_router_plugin.py](file:///Users/tobi/.t3/projects/kicad-alternative-router/integrations/kicad/kicad_alt_router_plugin.py) (Temp-Snapshot, DRC vor Publish, `.bak`, Exit-Codes `0/2/3`, Sidecar-Kopie) | Plugin `485==485`, `-o == input` `rc=1` |
| **P0** | Diff-Pair Boundary-Vias, Multi-Pad, Half-Routed | [diff_pair.rs](file:///Users/tobi/.t3/projects/kicad-alternative-router/crates/router-cpu/src/diff_pair.rs) (Start-/End-Vias, Leg-DSU, exakte `joined_edges`, Half-Routed-Fallback, Bundle-Radius, `pair_occ`) | `dp3pad`, `dp_bcu` |
| **P0** | Multi-Layer-Keepouts, feste Arcs, Via-Spans, Cutouts | [kicad_board_io.py](file:///Users/tobi/.t3/projects/kicad-alternative-router/scripts/kicad_board_io.py), [ir.rs](file:///Users/tobi/.t3/projects/kicad-alternative-router/crates/grid-core/src/ir.rs), [grid.rs](file:///Users/tobi/.t3/projects/kicad-alternative-router/crates/grid-core/src/grid.rs) (`GetLayerSet()`, Arc-Tessellation `<= 5 µm`, `top_layer`/`bottom_layer`, `holes_nm`) | `kicad_board_io` Unit-Check, `ml_keepout` |
| **P0** | 3 mm HV-Clearance-Overrides & Per-Net-Profiles | [drc-check/src/lib.rs](file:///Users/tobi/.t3/projects/kicad-alternative-router/crates/drc-check/src/lib.rs) (`max_clr`), [grid.rs](file:///Users/tobi/.t3/projects/kicad-alternative-router/crates/grid-core/src/grid.rs) (`net_to_profile`) | `enforces_large_per_net_clearance_override_3mm`, `hv3mm`, `hv3mm_ok` |
| **P0** | `allowed_layers`/`strict`/`max_vias` weich & fehlerhafte Inputs still geschluckt | [constraints.rs](file:///Users/tobi/.t3/projects/kicad-alternative-router/crates/grid-core/src/constraints.rs) (`deny_unknown_fields`, harte Intersection, Fehler bei unbekannten Layern), [router-cpu/src/lib.rs](file:///Users/tobi/.t3/projects/kicad-alternative-router/crates/router-cpu/src/lib.rs) (In-Layer-Check, `max_vias=0`, `via_cost_mult`) | `b_strict`, `mv0`, `bcu_only`, Skill `--selftest` |
| **P0** | `25 µm` Connectivity-Toleranz & Duplikat-Längen / T-Junctions | [router-cpu/src/lib.rs](file:///Users/tobi/.t3/projects/kicad-alternative-router/crates/router-cpu/src/lib.rs) (`tol_nm = 1.5 µm`, Pad-Pad-Overlap, Via-Spans), [length_match.rs](file:///Users/tobi/.t3/projects/kicad-alternative-router/crates/router-cpu/src/length_match.rs) (`normalize_and_dedup_segments`, Branch-Guard, Self-Clearance, `target_mm` + `all_routed`) | `b_feasible` (`26.724 mm`), `b_strict` (`met=False`), `meander_matches_two_net_group_within_tolerance` |
| **P1** | Stripline-Unstetigkeit & Embedded-Microstrip & Impedanz-Status | [impedance.rs](file:///Users/tobi/.t3/projects/kicad-alternative-router/crates/grid-core/src/impedance.rs) (stetiges Wheeler/Wadell-Modell, `EmbeddedMicrostrip`, `verified`/`status`), [router-cpu/src/lib.rs](file:///Users/tobi/.t3/projects/kicad-alternative-router/crates/router-cpu/src/lib.rs) (Post-Route-Verifier, Portfolio-Ranking) | `stripline_golden_reference_and_continuity`, `b_feasible`, `c_hs` |
| **P1** | Repair-Abbruch vor Runde-8-PlaneDrop-Fallback | [router-cpu/src/lib.rs](file:///Users/tobi/.t3/projects/kicad-alternative-router/crates/router-cpu/src/lib.rs) | kompiliert & E2E verifiziert |
| **P2** | Balancierter Stackup-Parser (einzeilig/locked), CLI `--validate-constraints`, `tag:`-Parsing, Auto-Diff (`_DP`/`_DN`, Power-Filter), self-contained Install, Skill-Doku & Selftest | [kicad_board_io.py](file:///Users/tobi/.t3/projects/kicad-alternative-router/scripts/kicad_board_io.py), [main.rs](file:///Users/tobi/.t3/projects/kicad-alternative-router/crates/router-cli/src/main.rs), [install_macos.sh](file:///Users/tobi/.t3/projects/kicad-alternative-router/integrations/kicad/install_macos.sh), [skills/kicad-autorouter](file:///Users/tobi/.t3/projects/kicad-alternative-router/skills/kicad-autorouter/SKILL.md) | `cargo test --workspace` (22/22), `route.py --doctor` (5/5), `--selftest` (beide Kopien) |

---

## 4. Bewusst offene Punkte für spätere Iteration
- Optionaler Export aktiver Constraints als `.kicad_dru`-Regeln, damit KiCad-DRC auch Impedanz-/Clearance-/Via-Budget-/Skew-Regeln extern gegenprüft (Opus Top-8 #8).
- Bei `crabby_face` `keep_locked` bleiben die 3 physisch durch gesperrte Vias blockierten Stellen offen — für echtes Weiterrouten dort müssten einzelne gesperrte Vias per Hand oder `--incremental`-Ausnahme gelockert werden.
- In `/Users/tobi/Documents/worskpace/skills` sind die Änderungen weiterhin bewusst **uncommitted/unpushed** (`M README.md`, `M kicad-review/SKILL.md`, `?? kicad-autorouter/`).
