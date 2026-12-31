# Wave 8.29 — Congestion-aware QFN escape repair

The experimental `--p6-qfn-repair` switch retries open connections at perimeter ICs. It defaults to off and conflicts with `--p6-off` and `--p6-escape-repair`. Existing routing settings keep the stricter plane check unless the caller explicitly requests `--p6-plane-contacted-only`.

## How the router selects a repair

1. [Select the closest eligible open pair](../../crates/router-cpu/src/pipeline/retry/cage.rs) on each net. One pad must be a rectangular, axis-aligned, elongated SMD lead in a detected array with at least three populated sides. Ordinary pad pairs on the same net cannot hide that lead. The detector uses geometry and can include other perimeter packages.
2. [Generate additional surface exits](../../crates/router-cpu/src/pipeline/retry/axial.rs) during local search. Follow the long axis to at least the end of the pad before turning 45°. Check both legs against live copper. Limit the reach beyond the pad to 1.1 mm and the lateral offset to 0.7 mm. Keep up to four additional cells per quadrant, excluding existing taps. [Geometry conversion](../../crates/router-cpu/src/geometry/convert.rs) reverses the order of the legs at the destination.
3. Try a direct connection first. For a blocked pair, consider up to six nearby movable nets, reserving a place for a source-side blocker if present. Temporarily remove nearby segments and vias in singles and pairs. Count newly available axial exits on the main grid before applying the quadrant quota. Prefer a positive gain, then fewer displaced nets, then more new exits. This score estimates access. A usable landing alone does not establish a complete route.
4. [Reroute the affected branches transactionally](../../crates/router-cpu/src/pipeline/retry/escape_repair.rs). Accept only if the target gains connectivity, existing pad groups survive, displaced nets reconnect, and the plane guard passes. New vias touching any pad on their own net are forbidden unless via-in-pad is enabled. Failed attempts roll back. Each pass considers at most 16 targets and 64 joint rerouting attempts, with four attempts per target or six for up to eight targets.

## Verification

The parent was `398321f`. Runs used an Apple M4, the release CLI and KiCad 10.0.7. All inputs were corpus copies, with tracks stripped in `all` mode. The same [KiCad wrapper](../../scripts/kicad_route_e2e.py) ran each configuration with automatic backend, heuristic policy, automatic threads and portfolio, 16 maximum iterations and window optimization. For example, on a prepared corpus board run

```sh
python3 scripts/kicad_route_e2e.py "$INPUT" --router-bin target/release/kicad-router \
  --backend auto --policy heuristic --threads 0 --portfolio 0 --max-iter 16 \
  --router-arg=--p6-qfn-repair --allow-drc-fail \
  -o "$OUT/qfn.kicad_pcb" --report-json "$OUT/qfn.json"
```

Omit the router argument for the default configuration. Add `--router-arg=--p6-plane-contacted-only` for the combined experiment. Use separate output paths. The wrapper retains failed boards for inspection and runs KiCad DRC at all severities after zone refill. It checks overlapping drills separately. The [pad audit](../check_pair_pads.py) refills each output again and compares connected sets of pad UUIDs by net. The via-in-pad audit checks each via center against the effective SMD copper polygon on its layer and compares net and position. This check is narrower than testing annular-ring overlap.

## Results

| Board | Mode | Opens | DRC errors | Vias | Wire (mm) | Route (s) |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| Raiden | Default | 7 | 0 | 221 | 963.591 | 2.57 |
| Raiden | QFN | 6 | 0 | 225 | 988.258 | 11.55 |
| Raiden | Contacted only | 7 | 0 | 221 | 963.591 | 2.66 |
| Raiden | Both | 4 | 0 | 226 | 1025.699 | 11.56 |
| RP Micro | Default | 18 | 7 | 74 | 490.409 | 2.67 |
| RP Micro | QFN | 18 | 7 | 74 | 490.409 | 9.01 |
| RP Micro | Contacted only | 18 | 7 | 74 | 490.409 | 2.82 |
| RP Micro | Both | 17 | 7 | 75 | 495.121 | 9.12 |
| Glasgow | Default | 56 | 4 | 627 | 3285.623 | 33.94 |
| Glasgow | QFN | 56 | 4 | 627 | 3285.623 | 46.33 |
| Glasgow | Both | 56 | 4 | 627 | 3285.623 | 42.73 |
| Tier 1 | Default | 0 | 0 | 27 | 368.147 | 0.54 |
| Tier 1 | QFN | 0 | 0 | 27 | 368.147 | 0.54 |
| Bunny | Default | 0 | 0 | 487 | 3010.009 | 26.02 |
| Bunny | QFN | 0 | 0 | 487 | 3010.009 | 24.15 |

Across 15 runs, no existing pad group split, no locked copper changed and no new via center appeared inside an SMD pad. Existing via-in-pad counts were two each on Raiden and RP Micro, one on Glasgow, zero on Tier 1 and nine on Bunny. A clean pass here means zero opens, DRC errors and overlapping drills. It does not certify via-in-pad manufacturability. KiCad reported zero drill overlaps, hole warnings or starved thermals. The router reported zero strict-plane foreign segments and zero constraint violations. No differential pairs, length groups or impedance solutions were requested.

All five default runs matched the parent’s copper inventories and DRC summaries. Changing only the plane guard preserved the same copper on Raiden and RP Micro. On both boards the locations and descriptions of KiCad errors and warnings matched the defaults across all four modes. This comparison uses geometry because importing a session can regenerate track UUIDs.

“Contacted only” enables the existing plane option alone. “Both” enables it together with QFN repair. Route time is one wall-clock observation per configuration, excluding KiCad import and verification. Some runs overlapped local test activity, including the Glasgow QFN run. These measurements do not establish a speedup over Freerouting.

### What changed on the boards

- **Raiden.** QFN repair restored GPIO35 while rerouting GPIO36 and GPIO34. The standard plane guard rejected several other otherwise connected candidates. For example, a GPIO13 candidate raised the rasterized GND fragment count from 200 to 201. This count is an internal estimate. With both options, GPIO13 and GPIO5 also connected, rerouting GPIO14 and the GPIO4/GPIO3 pair respectively. KiCad still reported four opens and a dangling XTAL_N track at (122.050, 131.675) mm.
- **RP Micro.** Both options together restored A0 by routing A1 first. The seven KiCad errors comprise six courtyard overlaps and one footprint type mismatch.
- **Glasgow.** Neither repair configuration recovered an open. Four footprint type mismatches remain.
- **Tier 1 and Bunny.** Both passed cleanly with the default settings and with QFN repair.

The [standard plane guard](../../crates/router-cpu/src/plane/guard/mod.rs) rejects increases in the total number of raster fragments. The contacted-copper variant instead checks groups that touch copper and preserves the contacts within each group. Both check pad connectivity and thermal starvation. Allowing extra isolated fragments may be undesirable for a specific board, so these two switches remain independent.

### Cost and limits

On Raiden the measured repair and polish stage rose from 1.66 s to 9.53 s with QFN repair. The pathfinder stage stayed near 0.54 s. The extra rerouting cost and the lack of additional clean boards rule out enabling this pass by default. A useful next experiment is to skip unproductive joint trials while retaining the four recovered connections under the combined settings.

Formatting and workspace Clippy with warnings denied passed, as did 456 Rust tests, 63 script tests and 72 benchmark tests. The release build succeeded. Cargo reported a future compatibility warning for `block 0.1.6`. The largest touched Rust file has 428 lines. The new tests cover eligibility before distance ranking, source-side blockers crowded out by destination blockers, saturated quadrants, rollback of segments and vias, exposed-pad via exclusion, both bend directions and isolation of unrelated open nets.
