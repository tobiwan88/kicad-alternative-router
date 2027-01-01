# Wave 8.32 — Skip clear cells when building the board outline

[Wave 8.31](wave831.md) limited the number of cells retained during QFN repair. Large grids still have to be rebuilt. A CPU sample from [Wave 8.30](wave830.md) showed repeated outline distance checks in that work.

The [outline rasterizer](../../crates/grid-core/src/grid/build/outline.rs) now uses the same row loop for serial and Rayon builds. For an interior point at distance *d* from the nearest edge, moving *s* nanometers can reduce the distance by at most *s*. With *c* equal to the larger nonnegative wire or via margin, the loop advances by at most ⌊(*d* − *c*) / pitch⌋ cells when skipping. It evaluates the landing cell, leaving a full pitch of slack for every skipped cell. Outside points and cells near edges still use the original predicates. Outlines with coordinate magnitudes at or above 2⁴⁴ nm use per-cell checks to avoid precision loss.

The shared grid builder serves both default routing and opt-in repair. Search pitches, cache limits and routing policies are unchanged. The former 1,876-line module now separates obstacle masks, planes, pad ownership, fixed copper and cell access. All changed Rust files have at most 200 lines.

## Outline parity

The two new tests compare every cell against a scalar reference. They cover a shifted outline with a narrow notch and a sloped edge, exact clearance boundaries, a larger wire than via margin, degenerate polygons and extreme coordinates. Grids of 49,750 and 50,000 cells exercise both sides of the parallel threshold.

A separate local probe read the five corpus DSNs with `BoardIR::from_dsn` and no sidecar or rule overrides. It evaluated each full bounding box at the board’s QFN run pitch and at 75 and 50 µm, starting at the lower bounding-box corner. The probe counted calls to `dist_pt_polygon_boundary` in the row loop and compared each output flag with an exhaustive evaluation.

| Board | Run pitch (µm) | Scalar distance calls | Wave 8.32 calls |
| --- | ---: | ---: | ---: |
| Raiden | 175 | 1,316,903 | 106,211 |
| RP Micro | 127 | 340,937 | 61,664 |
| Glasgow | 149.95 | 2,431,704 | 153,714 |
| Tier 1 | 175 | 540,193 | 66,794 |
| Bunny | 150 | 4,180,189 | 189,439 |

All 8,878,369 flags matched. Distance calls fell from 8,809,926 to 577,822 (93.4%). These counts describe isolated outline construction. Actual repair searches use smaller, shifted regions and also compute pad masks, planes and routes.

## Routing measurements

The [Wave 8.31 method](wave831.md#method) used release builds on Apple M4 with KiCad 10.0.7. The parent was `90934c9`. Both versions used `--p6-qfn-repair --p6-plane-contacted-only` for three serial pairs per board. Wave 8.32 ran first in pair one and the parent ran first in pairs two and three. Router wall time excludes board preparation and verification. macOS peak RSS measures the router process and can omit GPU allocations.

| Board | Build | Router times (s) | Median (s) | Median peak RSS (MiB) | Highest RSS (MiB) |
| --- | --- | --- | ---: | ---: | ---: |
| Raiden | 8.31 | 10.756, 10.809, 10.799 | 10.799 | 430.6 | 446.7 |
| Raiden | 8.32 | 10.089, 10.307, 10.234 | 10.234 | 410.8 | 412.5 |
| RP Micro | 8.31 | 6.009, 5.942, 6.035 | 6.009 | 139.3 | 139.6 |
| RP Micro | 8.32 | 5.776, 5.656, 5.807 | 5.776 | 144.2 | 147.0 |

Wave 8.32 was faster in all six pairs. Median routing time fell 5.2% on Raiden and 3.9% on RP Micro. Median peak RSS fell 19.8 MiB on Raiden and rose 4.9 MiB on RP Micro. Three samples per build on two boards support a local comparison only. The 10× target against Freerouting remains unverified.

## KiCad verification

The [KiCad wrapper](../../scripts/kicad_route_e2e.py) refilled zones, ran all DRC severities and checked drill overlaps separately. The five Raiden, RP Micro and Glasgow QFN configurations used fresh parent runs. The other five controls used saved Wave 8.31 outputs.

The [pad audit](../check_pair_pads.py) compared connected pad UUIDs by net after a second zone refill. All ten configurations and twelve timed outputs matched their references on pad connectivity, per-net track and via geometry, locked copper, via centers in SMD pads, DRC summaries, selected portfolio arms and non-timing phase 6 diagnostics.

| Board | Mode | Opens | DRC errors | Vias | Wire (mm) | Clean |
| --- | --- | ---: | ---: | ---: | ---: | :---: |
| Raiden | Default | 7 | 0 | 221 | 963.591 | No |
| Raiden | QFN | 6 | 0 | 225 | 988.258 | No |
| Raiden | QFN + contacted | 4 | 0 | 226 | 1025.699 | No |
| RP Micro | Default | 18 | 7 | 74 | 490.409 | No |
| RP Micro | QFN | 18 | 7 | 74 | 490.409 | No |
| RP Micro | QFN + contacted | 17 | 7 | 75 | 495.121 | No |
| Glasgow | QFN | 56 | 4 | 627 | 3285.623 | No |
| Tier 1 | Default | 0 | 0 | 27 | 368.147 | Yes |
| Tier 1 | QFN | 0 | 0 | 27 | 368.147 | Yes |
| Bunny | QFN | 0 | 0 | 487 | 3010.009 | Yes |

RP Micro had six courtyard overlaps and one footprint type mismatch. Glasgow had four footprint type mismatches. KiCad reported zero starved thermals, hole warnings and overlapping drills across all configurations. Internal thermal warnings remained at five sites on Raiden and 28 on RP Micro. Strict-plane foreign segments and constraint violations were zero. There were no requested differential pairs, length groups or impedance solutions.

Via centers inside SMD pads remained at two each on Raiden and RP Micro, one on Glasgow, nine on Bunny and zero on Tier 1. Clean DRC alone does not establish via-in-pad manufacturability.

Formatting, workspace Clippy with warnings denied, 463 Rust tests, 63 script tests and 72 benchmark tests passed. Cargo still flags the existing `block 0.1.6` dependency for future incompatibility.
