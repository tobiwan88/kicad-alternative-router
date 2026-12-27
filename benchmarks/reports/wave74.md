# Wave 7.4a — centered thermal escape

Run KiCad Python with `benchmarks/thermal_escape.py <routed.kicad_pcb> U5 10` on each W73e crabby1s fixed-strategy default. The probe works in a temporary directory, copies project rules, refills both boards and audits drill overlaps. It reports a diagnostic result and discards the edited board. It does not update router defaults.

Moving the /GND via to the W73e exact position cleared the U5 thermal error but left 0.075 mm to /RM_C on B.Cu against 0.200 mm required. Keeping the original via and taking the offset escape through y = 93.15 mm opened /LX. Centering the escape at y = 93.25 mm with a 45 degree approach to the existing via avoided both regressions.

| Strategy | Starved before / after | Opens before / after | /GND vias before / after | Added planar length |
|---|---:|---:|---:|---:|
| split_plane_6 | 5 / 4 | 6 / 6 | 162 / 162 | 0.025472 mm |
| split_plane_8 | 6 / 5 | 8 / 8 | 164 / 164 | 0.025473 mm |

Only /GND track geometry changed. Both cases removed the same F.Cu U5 pad 10 finding with no increased open counts by net, no geometric errors, no hole warnings and no overlapping drills. Three repeated checks on the same split_plane_6 input gave identical JSON. The two-segment extension reproduced this result and passed one split_plane_8 check. These are fixed-board checks. Neither board passes cleanly.

The global access-off retry on split_plane_6 reduced thermal errors from five to one but introduced opens on /LX, /RF_C and /RR_F. It was rejected. The retry guard now additionally rejects a new pad/zone/layer thermal finding or an unidentified remaining thermal. Next test a bounded implementation on newly routed boards with unchanged locked copper and matched open endpoints. Keep the candidate opt-in until independent controls pass.

## Wave 7.4b — integration in the KiCad wrapper

Use `--thermal-center-retry U5.10` with `scripts/kicad_route_e2e.py`. The selector names one footprint and pad. The option defaults off. Only full reroutes without active compiled constraints are eligible. The candidate must clear the requested pad's thermal finding, leave the edited net connected, avoid increased open counts on other nets and contain no geometric errors or drill overlaps. KiCad can change the ratsnest representative of an unchanged open, so this check does not prove endpoint equivalence on other nets. The report's stats and DRC refer to the selected board. On acceptance the retry record identifies the Rust metrics and constraint report as pre-edit. Local repair time is included in end-to-end time.

Fresh crabby1s reroutes used the W73e input, one fixed strategy, 13 fixed repair rounds and KiCad refill. Compare the selected board with the matching default using a second KiCad refill and per-net copper inventory.

| Strategy | Decision | Opens | Thermal errors before / selected | Vias | Selected wire (mm) |
|---|---|---:|---:|---:|---:|
| split_plane_6 | accepted | 6 | 5 / 4 | 451 | 2131.798 |
| split_plane_8 | rejected | 8 | 6 / 6 | 453 | 2229.983 |

Only three /GND segments changed on split_plane_6. The split_plane_8 candidate reduced the thermal count to five but retained one pre-existing /GND open. Its selected output preserved all original track and via geometry. Both outputs had zero geometric errors, drill overlaps and hole warnings. Neither passed cleanly. The earlier probe recorded a local improvement on both arms because it allowed pre-existing opens on the edited net.

One further full reroute per strategy reproduced both decisions, the same per-net copper differences and the same KiCad counts. These are diagnostic runs on one board family. No speed claim follows from them.
