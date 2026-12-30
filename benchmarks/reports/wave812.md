# Wave 8.12 — fixed-copper probes and early routing

The retry now masks columns where the candidate via annulus overlaps a same-net pad when via-in-pad is disabled. Only the single-net local grid changes. The final physical check still runs. With `--trace-thermals` and `--p6-retry-unrouted`, each remaining eligible pair gets a fresh fixed-copper search at 75 µm in each direction. For a successful candidate, intersect its geometry in a square extending 1.5 mm around the source with the live board. Names in the result are conflicts on that candidate, not a proof that every escape is blocked.

The opt-in `--p6-early-net=<name>` experiment attempts one eligible two-pad signal after fixed copper and coupled pairs, before ordinary PathFinder commits. It keeps global ownership, stamps crosstalk and omits the fine-grid path from global grid indices. The existing repair passes can subsequently move this copper. A successful insertion alone does not count as a final connection.

## Serial development runs

Use the [Wave 8.11 controls](wave811.md) with fresh disposable paths. Run the portfolio once without early insertion and add `--router-arg=--p6-early-net=/R_Y` or `--router-arg=--p6-early-net=/USB_PG_N` separately. Use the fixed arm without early insertion. Compare KiCad refill pad UUID groups, locked geometry and thermal identities to the corresponding Wave 8.7 board. These are exploratory runs without timing claims.

The first fixed-only pilot rejected both directions of both nets at the combined via check. After masking, /R_Y passed statically in both directions. The R21.1 candidate conflicted locally with /RR_F and /SW_FEED. The U2.21 candidate conflicted with /LM_C, /RR_C and a /R_P via.

### Rejected early /R_Y pilot

The early route closed /R_Y and /USB_PG_N. KiCad found two new /SCL opens and one /R_P open. The /VBAT_IN open remained. This raises total opens from three to four. Thermal UUIDs and locks stayed unchanged. /USB_P planar length increased from 31.697 to 62.046 mm. Reject this strategy even though it used ten fewer vias.

The previous /R_P via at (147.4625, 85.675) mm and the candidate /R_Y via at (147.31, 86.19) mm have a center spacing of 0.537 mm. Both diameters are 0.7 mm. The placements are therefore incompatible. These vias belong to different runs. Neither output had overlapping drills. No direct cause was established for the /SCL losses.

## Final controls

The early /USB_PG_N candidate increased modeled /GND island count from 17 to 19 at 75, 50 and 100 µm. For this net the guard found no new starved site or split pad group before rejecting the increased count. This is a raster prediction on the proposed geometry, not an observed KiCad fault. Keep the guard and distinguish detached slivers from copper carrying a pad or via in the next experiment.

| Run | Opens | Thermal errors | Drill overlaps | Vias | Wire mm |
|---|---:|---:|---:|---:|---:|
| Portfolio, no seed | 3 | 4 | 0 | 463 | 2311.211 |
| Portfolio, early /R_Y pilot | 4 | 4 | 0 | 453 | 2318.912 |
| Portfolio, early /USB_PG_N rejected | 3 | 4 | 0 | 463 | 2311.211 |
| Fixed split_plane_6, no seed | 6 | 5 | 0 | 451 | 2131.773 |

The final two rows had no pad-group changes, changed locks, thermal identity differences or geometric errors against their respective controls. The fixed arm's /RR_C candidate passed on fixed copper. /R_P and /CHG_GATE failed the modeled island count guard. No clean timing pairs. Format, Clippy, 336 Rust tests and 132 Python tests passed.
