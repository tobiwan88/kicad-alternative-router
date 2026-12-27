# Wave 7.4a — centered thermal escape

Run KiCad Python with `benchmarks/thermal_escape.py <routed.kicad_pcb> U5 10` on each W73e crabby1s fixed-strategy default. The probe works in a temporary directory, copies project rules, refills both boards and audits drill overlaps. It reports a diagnostic result and discards the edited board. It does not update router defaults.

Moving the /GND via to the W73e exact position cleared the U5 thermal error but left 0.075 mm to /RM_C on B.Cu against 0.200 mm required. Keeping the original via and taking the offset escape through y = 93.15 mm opened /LX. Centering the escape at y = 93.25 mm with a 45 degree approach to the existing via avoided both regressions.

| Strategy | Starved before / after | Opens before / after | /GND vias before / after | Added planar length |
|---|---:|---:|---:|---:|
| split_plane_6 | 5 / 4 | 6 / 6 | 162 / 162 | 0.025472 mm |
| split_plane_8 | 6 / 5 | 8 / 8 | 164 / 164 | 0.025473 mm |

Only /GND track geometry changed. Both cases removed the same F.Cu U5 pad 10 finding with no increased open counts by net, no geometric errors, no hole warnings and no overlapping drills. Three repeated checks on the same split_plane_6 input gave identical JSON. The two-segment extension reproduced this result and passed one split_plane_8 check. These are fixed-board checks. Neither board passes cleanly.

The global access-off retry on split_plane_6 reduced thermal errors from five to one but introduced opens on /LX, /RF_C and /RR_F. It was rejected. The retry guard now additionally rejects a new pad/zone/layer thermal finding or an unidentified remaining thermal. Next test a bounded implementation on newly routed boards with unchanged locked copper and matched open endpoints. Keep the candidate opt-in until independent controls pass.
