# Wave 8.28 — KiCad session import and QFN tap validation

## Why the importer skipped seven items

KiCad 10.0.7 exported two OpenJBOD footprints and seven Glasgow footprints with the same PCB reference, `REF**`. The DSN exporter made the references unique by adding suffixes starting at `_1`. Replaying those names in SES placement records produced one unresolved item on OpenJBOD and six on Glasgow. Even valid names carried a risk. For example, reimporting the placement for OpenJBOD R5 changed its coordinates from (139714293, 121599293) nm to (139714300, 121599300) nm.

The router does not move components. The [SES writer](../../crates/dsn-ses-io/src/ses.rs) now emits only the resolution inside the placement section. DSN placement parsing, route serialization and the public writer signature are unchanged. KiCad still reports import warnings normally. The regression fixture includes duplicate-reference aliases, a normal IC, both board sides and a routed trace.

## Pad access

The [tap generator](../../crates/router-cpu/src/tasks/tap_ports.rs) and [perimeter check](../../crates/router-cpu/src/escape/ports.rs) use the same primary search radius. A zero-cost fallback at the clamped grid coordinate has no validated surface escape. The perimeter check now excludes it while still accepting a genuine zero-distance tap. Local searches that disallow clamping still receive no fallback. The [perimeter tests](../../crates/router-cpu/src/escape/tests/perimeter.rs) cover both cases as well as a stranded QFN and a two-sided SOIC.

## Verification

The parent revision was `048dfc7`. Fresh before/after runs for OpenJBOD and Glasgow used the same inputs and search options. The other controls used the saved `w827_v2` reports. The wrapper ran with `--router-bin target/release/kicad-router --allow-drc-fail` so boards with routing failures remained available for inspection. KiCad refilled zones and ran DRC at all severities. The drill check ran separately. These single runs measure correctness only.

The two Crabby configurations share the same corpus copy. The fixed run used `--portfolio 1 --policy-arm=split_plane_6`. The portfolio run used `--max-iter 8 --p6-window-net-evict --p6-window-fine-pitch --p6-window-merge-chains --p6-window-pin-vias`. Preliminary runs with default options or mismatched portfolio and iteration settings were excluded. All included runs matched their reference report's input, strip mode and recorded search settings.

The audit compared footprint UUIDs, references, positions, orientations and layers with the source board. The prior-drift column counts placements differing from the input before this fix. Copper comparison used [per-net track and via inventories](../../scripts/copper_inventory.py), including widths, endpoint coordinates, drill sizes, layer spans and lock state.

| Run | Footprints | Prior drift | Opens | DRC errors | Hole warnings | Drill overlaps | Segments | Vias | Clean |
|---|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| bunny | 107 | 0 | 0 | 0 | 0 | 0 | 1950 | 487 | yes |
| cynthion | 348 | 0 | 38 | 14 | 0 | 0 | 5003 | 926 | no |
| ddr5 | 65 | 5 | 12 | 0 | 0 | 0 | 1211 | 280 | no |
| fixed | 153 | 3 | 6 | 5 | 0 | 0 | 2072 | 447 | no |
| glasgow | 272 | 0 | 56 | 4 | 0 | 0 | 4251 | 627 | no |
| olimex | 143 | 5 | 28 | 22 | 0 | 0 | 2731 | 382 | no |
| openjbod | 129 | 6 | 2 | 11 | 0 | 0 | 1235 | 262 | no |
| port | 153 | 3 | 3 | 4 | 0 | 0 | 2140 | 459 | no |
| raiden | 46 | 1 | 7 | 0 | 0 | 0 | 642 | 221 | no |
| rp_micro | 44 | 1 | 18 | 7 | 0 | 0 | 713 | 74 | no |
| tier1 | 8 | 0 | 0 | 0 | 0 | 0 | 276 | 27 | yes |

Across 11 runs on 10 boards, all 1,468 placement records matched the source, including the repeated board. The prior 24 discrepancies represent 21 distinct footprints. Skipped SES items fell from seven to zero on the two affected boards. All 11 per-net copper inventories and DRC summaries matched their baselines. Only Bunny and Tier 1 passed cleanly. All reports had `strict_plane_foreign_segs=0` and `constraint_violations=0`. No differential pairs, length groups or impedance solutions were requested.

Format and workspace Clippy with warnings denied passed. All 446 Rust tests, 63 script tests and 72 benchmark tests passed. The release build succeeded. Cargo separately flagged the dependency `block 0.1.6` for future incompatibility. Astra low found no actionable issues. The largest touched Rust module has 428 lines.

## Raiden escape diagnostic

All seven KiCad opens involve U1. A local probe loaded the final 642 segments and 221 vias as fixed copper into the Rust DRC engine. It scanned the 175 µm routing grid along either direction of each lead's long axis, from 0.30 to 1.10 mm beyond the pad end and within 0.70 mm laterally. The probe compared a straight segment from the pad center with an axial segment reaching at least the pad end followed by a 45° bend.

No straight exit reached a tested landing cell. Bent exits reached one cell for U1.37 and three for U1.40. The other five pins had none. As a diagnostic only, removing one net at a time from the in-memory copper inventory exposed bent exits for U1.4 (`Net-(U1-GPIO0)`), U1.6 (GPIO2), U1.10 (GPIO4 or GPIO6), U1.18 (GPIO12 or GPIO14) and U1.46 (GPIO40 or GPIO41). This measures local access only. Reconnecting displaced nets and checking the resulting board remain necessary.

## Opt-in repair trials

The existing `--p6-evict` option reduced opens in three single runs. VIP counts through-via centers inside at least one effective KiCad SMD pad polygon, including thermal pads.

| Board | Opens | DRC errors | Vias | VIP | Wire length (mm) |
|---|---:|---:|---:|---:|---:|
| Raiden | 7 → 4 | 0 → 0 | 221 → 218 | 2 → 1 | 963.591 → 1039.567 |
| RP Micro | 18 → 16 | 7 → 7 | 74 → 76 | 2 → 3 | 490.409 → 518.079 |
| Glasgow | 56 → 51 | 4 → 4 | 627 → 646 | 1 → 1 | 3285.623 → 3441.240 |

Raiden switched from `m1_fast_balanced` to `m1_critical_first`. Six original opens closed, GPIO47 remained open, and GPIO14, GPIO33 and GPIO36 became open. Adding `--p6-retry-unrouted` to eviction left four opens. Separately, `--p6-window-fine-pitch` and `--p6-escape-repair` each left seven. These trials had no drill overlaps, hole warnings, foreign segments on strict planes or constraint violations.

Eviction stays opt-in. The next experiment should test axial surface exits during local repair and require full reconnection of displaced nets with no new VIPs. None of the three boards passed cleanly.
