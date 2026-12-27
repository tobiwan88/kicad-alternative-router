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

## Wave 7.4c — DDR5 J1.195 ground connection

Run KiCad Python with `benchmarks/bridge_escape_probe.py <routed.kicad_pcb> J1.195 J1.196`. The inputs are two new serial split_m1_fast runs with one strategy, 13 fixed repair rounds and final masks, plus the W73e final1 output. All three produced identical diagnostic JSON. The probe operates on temporary copies. It does not publish the candidate or select pads automatically.

The first DQ2 through via blocked the opposite pad's direct plane drop. Reuse its depth for the GND via, remove the next DQ2 via and join the retained third via with a four-segment bypass on B.Cu. The generator uses the pad row, via size, trace width and board clearance. It does not import donor geometry. A separate exploratory donor-path check motivated this experiment.

| Measurement | Before | Candidate |
|---|---:|---:|
| KiCad open items | 10 | 9 |
| GND connected pad group sizes | 111, 1, 1 | 112, 1 |
| DQ2 connected pads | 2 | 2 |
| DQ2 vias | 5 | 3 |
| DQ2 planar length (mm) | 17.802693 | 17.544471 |
| GND vias | 108 | 109 |
| GND planar length (mm) | 137.232918 | 138.832918 |

After refill, every existing pad group on all 224 assigned nets remained connected. The isolated J1.195 pad joined the largest GND group. Only DQ2 and GND track/via inventory changed. No KiCad errors, hole warnings or drill overlaps occurred. J1.184 is still isolated. Shorter DQ2 does not establish timing compliance. No clean pass or speed claim.

## Wave 7.4d — transactional bridge retry

The KiCad wrapper now accepts `--bridge-retry J1.195 J1.196` for one explicit attempt on a full route without active compiled constraints. The first selector identifies an isolated pad, the second the opposite-side signal. This remains opt-in because connectivity and DRC do not establish signal timing. The report's Rust metrics and constraint report describe the original route when the retry succeeds. Final stats, DRC and end-to-end time include the selected output and retry work as applicable.

W74d used the W73e DDR5 input with `--portfolio 1 --router-arg=--policy-arm=split_m1_fast --router-arg=--p6-fixed-rounds=13 --router-arg=--p6-final-masks`. Run three serial pairs, alternating which option goes first. A seventh run supplied the negative control. Independently reload each output, refill zones, audit drills, compare all assigned pad components and inventory tracks and vias.

| Selected output | Runs | Opens | Vias | Planar mm | Changed nets |
|---|---:|---:|---:|---:|---|
| Baseline | 3 | 10 | 284 | 929.164 | — |
| J1.195 with J1.196 | 3 | 9 | 283 | 930.506 | GND, DQ2 |
| J1.184 with J1.185 | 1 | 10 | 284 | 929.164 | none |

Every saved output had zero KiCad violations and overlapping drills. No clean pass. On every accepted run only GND merged pad groups across 224 nets. Locked tracks and vias and foreign-net track/via inventory are guarded. The check does not compare filled zone polygons or validate DDR timing. No speed claim, as local checks add latency and tests overlapped part of the series.

The negative control rejected the CA13 transition to In2.Cu. Its proposed ground via also conflicts with DQ5 on B.Cu, about 0.299 mm from the trace centerline against a minimum 0.385 mm. Supporting another layer transition alone cannot resolve this case.

## Wave 7.4e — close the remaining ground connection

On the W74d J1.195 output, a 25 µm grid scan from J1.184 found no reachable free via location in the sampled rear-side corridor. The scan used track capsules and pad bounding boxes and is not a continuous infeasibility proof. Removing DQ5 from the scan exposed a candidate site. The same-side retry now moves the first DQ5 through via 0.700 mm inward and uses its former position for GND. It computes a short octilinear approach relative to the pad row and neighboring via. It currently handles horizontal rows only. KiCad checks the saved board after each attempt.

Repeat the W74d fixed-strategy command with `--bridge-retry J1.195 J1.196 --bridge-retry J1.184 J1.180`. Three fresh serial runs produced identical counts. The selectors are explicit and this is not an automatic choice of repair targets. Each comparison against W74d repair1 preserved the previous pad groups on 224 nets. The new GND group contains all 113 pads. Only DQ5 and GND tracks/vias changed. CA13 and DQ2 stayed unchanged.

| Selected output | Opens | Vias | Planar mm | DQ5 mm |
|---|---:|---:|---:|---:|
| J1.195 only | 9 | 283 | 930.506 | 13.670684 |
| Both ground pads | 8 | 284 | 933.290 | 14.080734 |

A negative control using J1.185 as the second signal rejected the unsupported CA13 transition and kept the J1.195 result unchanged. A fifth run then retried J1.184 with J1.180 after that rejection and produced the same eight-open result. Independent refills found zero violations and no drill overlaps. The remaining opens are CA6, DQ1, DQ3, DQ4, DQ7, DQS_P, OTD_CA_A and TDQS_N. DQ5 timing is unknown. All runs still fail clean pass.
