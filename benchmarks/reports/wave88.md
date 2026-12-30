# Wave 8.8 — transactional thermal detours

Experimental switch `--thermal-relief` runs after ordinary stitching, before final verification. The target set is the difference between routed and static predicted thermal failures on outer-layer through-hole pads. Candidates displace a mutable, axial foreign trace by 100–700 µm, keeping both endpoints and using 45-degree transitions. At most twelve legal candidates per strategy reach the expensive checks. The pass excludes compiled differential pairs, length groups, width or clearance overrides, forbidden layers and fixed segments.

Commit requires legal geometry, preserved pad partitions on the moved net, resolution of the target and preservation of the plane guard. Rejection rolls the transaction back. A synthetic test recovers a spoke while retaining a locked track. A separate test checks an explicitly constrained blocker. The raster approximation does not certify KiCad refill.

## Development evidence

Repeat the [Wave 8.7 commands](wave87.md) with `--router-arg=--thermal-relief`. The two final diagnostic runs used a release build on prepared crabby_1s, one per configuration. An earlier fixed-arm pilot without the smallest two offsets also accepted zero edits. No timing comparison is justified.

| Strategy | Clearance rejects | Still starved | Committed | Opens | Starved | Vias | Wire mm |
|---|---:|---:|---:|---:|---:|---:|---:|
| split_plane_6 | 9 | 4 | 0 | 6 | 5 | 451 | 2131.773 |
| Eight-iteration portfolio | 6 | 10 | 0 | 3 | 4 | 463 | 2311.211 |

Both failed clean pass with no overlapping drills or other errors. Rejection counts describe candidates across the board. No causal inference about an individual pad follows from the totals. Keep this pass off by default. Next test an independent path from an isolated spoke island to a supported pour. Counting the thermal pad itself as an anchor would accept a circular connection.

Independent KiCad Python checks compared each final output to its corresponding Wave 8.7 board after refill. Neither pair had any changed net copper, changed lock geometry, lost pad groups, or added or removed thermal identities.
