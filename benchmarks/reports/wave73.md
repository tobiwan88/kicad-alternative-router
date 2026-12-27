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
