# Wave 8.10 — moving one trace to anchor an island

The opt-in `--thermal-anchor` pass can now move a single foreign segment when it blocks a through via. Direct placements have priority. The pass samples a five-by-five grid around a blocked point, keeping the same raster island membership on every pour. It accepts a direct legal via or retains a sample with greater distance to the same sole blocker. This heuristic may miss a feasible location. Existing same-net via centers within 1 µm are excluded because reusing a drill does not prove a new full-stack connection.

For each eligible blocked point, test offsets in 25 µm steps up to 700 µm in the segment's local integer coordinates. The perpendicular displacement for diagonals is √2 times this step. The path can start bending at an existing endpoint. Fixed tracks, compiled differential pairs, length groups, layer restrictions and width or clearance overrides exclude moves. Trace displacement and via insertion share a rollback transaction. Require legal replacement traces and via, preserved displaced-net pad groups, no new plane guard failures and recovery of the target. An edit that already resolves the target before adding a via is rejected here. No detour alone is committed by this pass.

Use the [Wave 8.9 procedure](wave89.md) on disposable copies of prepared crabby_1s. The portfolio pilot, finer offsets, endpoint bends and subcell refinement each left three opens and four KiCad thermal errors. The pilot mixed eight failed attempts into the 577 placement rejections. The final implementation records the two populations separately in `anchor_rejections` and `joint_rejections`. Obstacle categories describe the first rejected path clearing the new via for that placement. They do not prove that every possible path meets the same obstacle.

## Why stop moving this blocker?

The diagnostic portfolio had 577 rejected centers. Eight had a single blocking trace. At each of the eight refined positions the first detour that cleared the candidate via collided with an existing via on a different net. Comparing the trace coordinates to the output board identifies the diagonal B.Cu segment as /USB_P. The only two vias within 2 mm of its midpoint are on /USB_N. The geometry is consistent with a differential pair even though this run had no compiled pair constraint protecting those traces. This observation does not establish the pair's impedance or skew limits.

Both thermal detour passes now reuse the window optimizer's inferred pair and clock exclusions in addition to compiled constraints. The selection rule uses no board or signal identifiers. A regression with an uncompiled DATA_P and DATA_N pair checks that the original obstacle remains in place. The inference requires recognizable names and at least two pads on each pair member. It cannot replace explicit constraints.

## KiCad checks

One guarded release run per strategy, serial with independent KiCad refill against each Wave 8.7 board. Neither passed. No altered locked geometry, lost pad groups, changed net copper, added or removed thermal identities, geometric errors or drill overlaps were observed. Trace runs are excluded from timing comparisons.

| Strategy | Opens | Thermal errors | Vias | Wire mm |
|---|---:|---:|---:|---:|
| split_plane_6 | 6 | 5 | 451 | 2131.773 |
| Eight-iteration portfolio | 3 | 4 | 463 | 2311.211 |

The portfolio rejected all eight attempted detours as protected. A subsequent change moves the sensitive-net exclusion ahead of the transaction budget and also protects the via target. The original raster rejection counts remain useful for diagnosis.

### Endpoint audit

A fresh KiCad DRC with refill and all severities found the same open between U4.7 and U1.7 on /USB_PG_N in both outputs, with identical endpoint UUIDs. The portfolio output contains only the two pad entries for this net. The smaller pad is 0.25 × 0.825 mm. This is a useful candidate for a generic access and path failure trace. There is no evidence yet that the narrow pad causes the failure.

The other portfolio opens are /R_Y and the /VBAT_IN front zone to J4.2. The fixed strategy has two /SCL opens plus /CHG_GATE, /R_P and /RR_C. No /GND open appears in these two DRC reports. The /GND thermal errors still count against clean pass. Keep thermal repair off by default and investigate same-layer island bridges without disturbing sensitive neighbors.

The final portfolio rerun after early exclusion recorded 577 rejected centers and zero joint attempts. Independent refill confirmed the same copper, locks, pad groups and thermal identities. The fixed-arm measurement above predates early exclusion. Final checks passed with 325 Rust tests and 132 Python tests, formatting and Clippy.
