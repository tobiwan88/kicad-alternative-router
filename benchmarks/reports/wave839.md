# Wave 8.39 — Full-width plane escape past one movable via

**OpenJBOD reached zero opens.** A 40.3 µm shift of the SDA via let U1.19 reach U1.57 with a 254 µm GND trace. KiCad joined the isolated pad to the other 147 GND pads. The board still fails clean pass with two annular width and nine hole clearance errors. Neither their locations nor the 123 warning sites changed.

## Decision and evidence

[Wave 8.38](wave838.md) identified a 34 µm gap deficit. The research review recommended testing clearance on a routed copy before expanding the search. The PM review required a pad-group gain, fixed oscillator copper and controls across other board families. The existing clock classifier can miss XIN and XOUT, so the new move explicitly protects these tokens. No global classifier or default changed.

On copies of the parent output, a 254 µm trace with a 210 µm lateral offset closed GND, but KiCad measured only 79.9 µm of clearance to SDA against a 127 µm minimum. Moving SDA 50 or 100 µm away and reconnecting both ends removed that extra violation. The router chose a different offset of 203.2 µm. In the exported copper the centerline is 596.9 µm from the shifted via. Subtracting the 342.9 µm via radius and 127 µm trace radius leaves exactly 127 µm.

## Scope of the repair

The opt-in [plane pass](../../crates/router-cpu/src/plane/reconnect.rs) uses its existing eight-pair budget. After both local grid searches fail for a pending singleton, the [fallback](../../crates/router-cpu/src/plane/exit.rs) tries up to five offsets per side. It exits an elongated surface pad along its axis, turns 45° and lands inside the destination pad on the same layer. Disabling shove disables this fallback.

Only one mutable signal via with two movable track ends may move, by at most 100 µm. Fixed objects, power pours, protected signals and rule overrides on the displaced net exclude a move. The existing shove engine checks clearance, layer rules, via limits and the signal pad partition. The move must also retain incidental track contacts, including SDA on Back, and preserve the plane guard. A failed reconnect rolls back the move.

Continuing after success added 11.381 mm in total on the first diagnostic run. Stopping only for that net still added 4.743 mm, including a redundant repair on the already connected 51-pad `/+3.3vSB` supply. Ending the pass after the first successful via move limited the increase to 3.555 mm. This cap can defer another real split on other boards.

## Verification

Compare revision `666abd6` and this revision using the [Wave 8.37 command](wave837.md#reproduction-and-safeguards) with both `--router-arg=--p6-final-masks` and `--router-arg=--p6-plane-reconnect`. The parent results came from the saved Wave 8.38 outputs. The automatic portfolio chose the same strategy for each pair. KiCad 10.0.7 ran independently with `--refill-zones --severity-all`.

| Board | Opens before → after | Errors | Warnings | Vias | Wire after (mm) | Clean |
| --- | ---: | ---: | ---: | ---: | ---: | :---: |
| OpenJBOD | 1 → 0 | 11 | 123 | 266 | 2079.371 | No |
| DDR5 | 10 → 10 | 0 | 0 | 284 | 929.164 | No |
| Raiden | 7 → 7 | 0 | 8 | 221 | 963.591 | No |
| RP Micro | 18 → 18 | 7 | 43 | 74 | 490.409 | No |
| Tier 1 | 0 → 0 | 0 | 0 | 27 | 368.147 | Yes |
| Bunny | 0 → 0 | 0 | 23 | 487 | 3010.009 | Yes |

Three OpenJBOD runs matched in copper, [pad groups](../check_pair_pads.py) and KiCad findings. Only GND and `/Environment/SDA` changed from the parent. XIN and locked copper stayed fixed. The five controls retained their copper. No board lost a pad group, changed error or warning sites, or gained a via center inside an SMD pad. Those via counts were 2, 0, 2, 2, 0 and 9 in table order.

All six pairs had zero drill overlaps, hole warnings, KiCad starved thermal errors, internal DRC violations, strict-plane foreign segments and reported constraint violations. No differential pairs, length groups or impedance solutions were requested. The router still reports one unrouted task, nine estimated open components and two thermal risk sites on OpenJBOD. The independent refill is decisive for connectivity. Raiden and RP Micro retain five and 28 internal thermal risk sites respectively. The two clean controls remain the only passes. No speed comparison was made.

[Five regression tests](../../crates/router-cpu/src/plane/exit/tests.rs) cover full-width connection, rotation, multiple blockers, fixed and protected copper, layer bans and rollback on a lost branch without pads. Formatting, workspace Clippy with warnings denied, 476 Rust tests, 63 script tests and 72 benchmark tests passed. Cargo still flags future incompatibility in `block 0.1.6`.

**Remaining blockers.** Raiden U1.46 and DDR5 J1.184 and J1.195 remain isolated in the unchanged controls. Check the physical exit and destination geometry before increasing the move budget. OpenJBOD needs separate investigation of the existing DRC errors. A connectivity gain alone cannot qualify it for release.
