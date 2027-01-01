# Wave 8.33 — Reconnect displaced QFN branches

The opt-in QFN pass recovered four more connections than [Wave 8.32](wave832.md) across two configurations. Glasgow gained `/D3` and `/FLAGC` under the standard plane guard. Raiden gained `GPIO1` and `GPIO47` with the contacted-only guard. **Raiden also gained two isolated copper warnings in that mode.** Tier 1 and Bunny remain the only clean boards.

## Change

- The [local QFN search](../../crates/router-cpu/src/pipeline/retry/roi.rs) now uses the existing [clearance calculations](../../crates/router-cpu/src/pipeline/dyn_stamp.rs) for copper and drill radii separately. Applying the hole clearance to the full via diameter can block legal channels. Final geometry checks, boundary tolerances and plane guards are unchanged.
- The [axial exit search](../../crates/router-cpu/src/pipeline/retry/axial.rs) keeps four additional landings per quadrant for the target. A displaced branch gets up to 16 because the newly routed target can block its shortest exits. The [repair step](../../crates/router-cpu/src/pipeline/retry/escape_step.rs) distinguishes the two roles explicitly. Only a target can carry [cached grids](../../crates/router-cpu/src/pipeline/retry/roi/grid.rs). Search pitches, memory limits and trial budgets stay the same.
- The [via fence test](../../crates/router-cpu/src/pipeline/retry/roi/tests.rs) checks a 100 µm trace between two rows of 500 µm vias. At 425 µm from each via center the route is legal. At 390 µm the search rejects it. The [exit test](../../crates/router-cpu/src/pipeline/retry/axial_rank_tests.rs) checks both quotas, retention of the shortest exits and legality of both legs.

## Verification

The parent was `008d481`. The [Wave 8.29 setup](wave829.md#verification) used corpus copies, automatic backend and portfolio, heuristic policy, 16 iterations and window optimization. QFN means `--p6-qfn-repair`. Contacted adds `--p6-plane-contacted-only`, which allows detached fill without a copper contact. Neither switch is enabled by default.

| Board | Mode | Opens | DRC errors | Vias | Wire (mm) | Clean |
| --- | --- | ---: | ---: | ---: | ---: | :---: |
| Raiden | Default | 7 | 0 | 221 | 963.591 | No |
| Raiden | QFN | 6 | 0 | 225 | 988.085 | No |
| Raiden | QFN + contacted | 2 | 0 | 241 | 1079.725 | No |
| RP Micro | Default | 18 | 7 | 74 | 490.409 | No |
| RP Micro | QFN | 18 | 7 | 74 | 490.409 | No |
| RP Micro | QFN + contacted | 17 | 7 | 75 | 495.196 | No |
| Glasgow | QFN | 54 | 4 | 631 | 3312.534 | No |
| Tier 1 | Default | 0 | 0 | 27 | 368.147 | Yes |
| Tier 1 | QFN | 0 | 0 | 27 | 368.147 | Yes |
| Bunny | QFN | 0 | 0 | 487 | 3010.009 | Yes |

The [KiCad 10.0.7 wrapper](../../scripts/kicad_route_e2e.py) refilled zones, ran all DRC severities and audited drill overlaps. The [pad audit](../check_pair_pads.py) compared connected pad UUIDs after another refill against the saved Wave 8.32 outputs. All ten configurations preserved existing pad groups and locked copper. All three default controls matched their parent track and via inventories exactly. No new via centers landed inside SMD pads. Counts remained two on Raiden, two on RP Micro, one on Glasgow, zero on Tier 1 and nine on Bunny. This check does not cover annular-ring overlap.

- **Raiden with both options** went from four to two opens. `GPIO1` required rerouting `GPIO2` and `GPIO4`, while `GPIO47` required rerouting `GPIO34`. The route used 15 more vias and 54.026 mm more wire. `/EN` and `+3.3V` remain open. KiCad reported two new `isolated_copper` warnings on the front `+3.3V` zone in the initial run and all three repeats. The existing dangling `XTAL_N` warning remains. With the standard guard, Raiden stayed at six opens without new warnings.
- **Glasgow with QFN** went from 56 to 54 opens with four more vias and 26.911 mm more wire. The router reconnected `/D4` and `/D1` before routing `/D3`. It connected `/FLAGC` directly. Four footprint type mismatches remain.
- **RP Micro** kept the previous connectivity, including the recovered `A0` with both options. Its errors remain six courtyard overlaps and one footprint type mismatch.

KiCad error sites were unchanged. All configurations had zero hole warnings, overlapping drills, KiCad starved thermal errors, strict-plane foreign segments and constraint violations. Internal thermal risk warnings remained at five sites on Raiden and 28 on RP Micro. No differential pairs, length groups or impedance solutions were requested.

## Exit selection on Raiden

Exploratory runs used both switches. Separate radii alone recovered `GPIO47`. Widening only the reconnect quota to 24 with the original radii recovered `GPIO1`. With separate radii, eight reconnect exits per quadrant missed `GPIO1`, while 16 and 24 recovered both nets. Widening the target quota as well under the original radii lost `GPIO5`. Three experiments spread four reconnect exits over different distances. One kept both gains with the same two warnings. The other two avoided the warnings but left three opens. The chosen cap is the smallest tested fixed quota that preserved both gains.

## Repeated measurements

On Apple M4, each release build ran three times per board with both options. The candidate ran first in the first pair and the parent ran first in the next two. The [wrapper](../../scripts/kicad_route_e2e.py) measured router wall time separately from KiCad preparation and verification. Peak RSS came from macOS child-process resource usage and may omit GPU allocations. All twelve timed outputs matched the corresponding build’s reference pad groups, copper inventories, via-in-pad sites and DRC summaries.

| Board | Build | Router times (s) | Median (s) | Median peak RSS (MiB) |
| --- | --- | --- | ---: | ---: |
| Raiden | 8.32 | 10.368, 10.074, 10.069 | 10.074 | 450.8 |
| Raiden | 8.33 | 10.463, 10.597, 10.642 | 10.597 | 392.9 |
| RP Micro | 8.32 | 5.651, 5.724, 5.697 | 5.697 | 133.9 |
| RP Micro | 8.33 | 5.251, 5.477, 5.303 | 5.303 | 129.1 |

Median time rose 5.2% on Raiden and fell 6.9% on RP Micro. These small samples do not establish a general speedup or the 10× target against Freerouting.

Formatting, workspace Clippy with warnings denied, 465 Rust tests, 63 script tests and 72 benchmark tests passed. Cargo still flags the existing `block 0.1.6` dependency for future incompatibility.
