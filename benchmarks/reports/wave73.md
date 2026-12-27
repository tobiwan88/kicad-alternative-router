# Wave 7.3 — clearance masks and KiCad round trips

## Olimex ESP32 PoE M2

For a fixed SES from the w73b split_plane_6 run, the via at (97.715, 104.3687) mm belongs to GND. KiCad assigned it to GPIO26 during SES import before zone refill. The prepared board still held 608 generated teardrop zones from the old routing. Removing these in memory before importing **the same SES** preserved GND at import, after zone fill and after save/reload. Twenty ordinary zones and eight rule areas remained. The 0.025 mm MICRO_SD1.CH1 clearance finding disappeared.

The w73c diagnostic used the original project rules and a second CLI refill on both boards. The unmodified input gave 31 opens and 19 errors. With stale teardrops removed, the same SES gave 34 opens and 16 errors. The three remaining clearance errors involve Class4_EN1 pads. This is an input correction, not a clean pass or a direct measure of router performance. A newly routed board can have different copper because removing derived zones also changes DSN and metadata.

For complete reroutes only, remove unlocked generated teardrops before metadata extraction, DSN generation and reimport. Preserve rule areas, locked zones, ordinary zones and all incremental modes. This does not regenerate teardrops from the new tracks. The old prepared PCB and DSN must be replaced as a pair before another paired comparison. Validation checks the prepared PCB for stale generated zones. It cannot certify an arbitrary separately supplied DSN matches that PCB.

## Opt-in search experiment

The new `--p6-exact-stamps` separates drill and copper radii for dynamic obstacle masks, keeps repair margins intact and frees the starting cell of a local endpoint search. The exact DRC still checks the resulting copper. The option combines three changes, so these runs cannot attribute a gain to any one change. Default and `--p6-off` keep their previous behavior. Separate dense reference tests cover both settings.

The earlier w73b binary enabled these search changes globally. It produced 7 opens on the DDR5 testbed and 2 opens with 3 thermal errors on crabby_1s for three repetitions each. The two clean local controls passed once each. The w73d binary compares the opt-in against its own default using the KiCad wrapper, with zone refill and a second CLI DRC. No timing claim is made.

| w73d board | Default opens / errors | Exact opens / errors | Increased open counts in exact mode |
|---|---:|---:|---|
| DDR5 testbed | 12 / 0 | 7 / 0 | CA4 |
| crabby_1s | 6 / 5 | 2 / 3 | /3V3_LOGIC, /LX |
| Olimex | 28 / 22 | 27 / 22 | GND (+2), +3.3VLAN (+2), GPIO19 EMAC_TXD0, U4 RXD3 |

All six independent refill checks matched the wrapper counts by error class and open count. No drill overlaps. All failed clean pass. The winning portfolio arm changed in every pair. Do not promote the option. Isolate the radius and repair effects with the same arm before further tuning.

New private working copies of Olimex, H616 and OpenJBOD were prepared and validated in benchmarks/runs/w73c/prepared. The old cached corpus remains untouched. Freeze new hashes for future paired comparisons.

## W73e — fixed strategies and the clearance boundary

Run the KiCad wrapper with `--portfolio 1 --router-arg=--policy-arm=<strategy> --router-arg=--p6-fixed-rounds=13` on the same unrouted inputs as W73d. Use no extra flag for default, `--router-arg=--p6-exact-stamps` for exact and `--router-arg=--p6-stamp-parts=<mode>` for isolated changes. The first eight default/exact observations use the W73d binary. Individual parts and the repeated DDR5 pairs use the W73e binary. All are serial diagnostic runs. Builds and tests overlapped part of the series, so exclude timing from speed claims.

- `radii` separates drill and copper clearances.
- `margins` preserves full radii in late repair.
- `start` frees the first cell of the local endpoint search.
- `boundary` uses the internal DRC comparison (distance < radius − 0.5 nm) in full and clipped dynamic masks. The previous comparison blocks distances through radius + 500 nm. Exact retains the previous comparison and combines the first three parts.

Each row represents one run. The last column compares open counts per net against the same strategy's default. Repeated names indicate multiple additional opens. A second KiCad refill matched open totals and error classes. No overlapping drills occurred. All errors on the power board were starved thermals.

| Board | Strategy | Mode | Opens | Errors | Vias | Wire (mm) | Increased opens |
|---|---|---|---:|---:|---:|---:|---|
| crabby1s | split_plane_6 | default | 6 | 5 | 451 | 2131.773 | — |
| crabby1s | split_plane_6 | exact | 5 | 2 | 478 | 2296.262 | /LX |
| crabby1s | split_plane_8 | default | 8 | 6 | 453 | 2229.983 | — |
| crabby1s | split_plane_8 | exact | 2 | 3 | 472 | 2371.548 | /3V3_LOGIC |
| ddr5 | split_m1_fast | boundary | 10 | 0 | 289 | 957.999 | — |
| ddr5 | split_m1_fast | default | 12 | 0 | 280 | 899.523 | — |
| ddr5 | split_m1_fast | exact | 7 | 0 | 285 | 953.471 | CA4 |
| ddr5 | split_m1_fast | margins | 15 | 0 | 263 | 845.082 | CA10, CA8, CLK_N, DQ6, DQ0, DQS_N |
| ddr5 | split_m1_fast | radii,margins,boundary | 7 | 0 | 285 | 953.471 | CA4 |
| ddr5 | split_m1_fast | radii,margins | 7 | 0 | 285 | 953.471 | CA4 |
| ddr5 | split_m1_fast | radii | 13 | 0 | 277 | 870.239 | VDDQ, VDDQ, CLK_P, CA4, CA1 |
| ddr5 | split_m1_fast | start | 12 | 0 | 280 | 899.523 | — |
| ddr5 | split_plane_8 | default | 12 | 0 | 291 | 977.61 | — |
| ddr5 | split_plane_8 | exact | 7 | 0 | 284 | 953.262 | CA4 |

Both strategies lost the same CA4 connection from J1 pad 179 to U1 pad J3 with exact masks. Radii alone reproduced the loss on split_m1_fast. Margins alone did not. The power-board regressions are strategy-dependent. Inspect /LX on split_plane_6 and /3V3_LOGIC on split_plane_8 separately.

Three further alternating pairs (default first, boundary first, default first) with the same W73e binary reproduced 12 versus 10 opens. All three closed CS_N and TDQS_N with no increased open counts. No KiCad errors, warnings or overlapping drills appeared in these DDR5 pairs. The per-net copper comparison reported 22 changed nets each time. CLK_P grew from 20.372 to 25.768 mm with one extra via. CA4 grew from 19.186 to 23.656 mm with two extra vias. DQS_N and TDQS_P also changed. DQS_P and TDQS_N lacked reference track/via geometry. Do not infer preserved pair quality. No candidate meets clean pass.

### W73e — final scheduled pass only

`--router-arg=--p6-final-masks` applies separate radii, full margins and the DRC boundary only to unresolved tasks in the first pass of the last scheduled repair round. Restore normal masks before blocker displacement. This does not freeze copper in subsequent passes. A budget exit or an earlier stall can bypass the option. The `phase6.final_mask_pending` metric counts tasks queued on entry, including any subsequently skipped for time. It does not count successful repairs.

After one exploratory run, repeat with the CLI flag for three alternating pairs on DDR5 split_m1_fast (13 scheduled and completed rounds). All three yielded the same net-level differences in KiCad after refill. Open items fell from 12 to 10. CS_N closed and GND lost one open. Zero other KiCad errors, zero overlapping drills and zero increases in open counts per net. Tracks or vias changed only on CS_N and GND as checked by `benchmarks/check_net_copper.py`. Total vias rose from 280 to 284 and wire from 899.523 to 929.164 mm. Both results fail clean pass. The three pairs predate the telemetry-only addition.

One additional run per strategy with the counter enabled gave 12 queued tasks on DDR5 split_m1_fast, 13 on DDR5 split_plane_8 and 9 on crabby1s split_plane_6. Against the original W73d fixed-strategy controls, the first reproduced the two-net change. The second kept all 12 opens with no per-net increases and changed only CA13 and DQ1 (291 to 286 vias, 977.610 to 942.737 mm). Neither DDR5 output had KiCad warnings. The power board kept identical track and via geometry, 6 opens, 5 thermal errors and 13 warnings. Keep this option experimental.
