# Wave 8.11 — two-pad retries and same-layer thermal bridges

Two independent experimental flags remain off by default.

* `--p6-retry-unrouted` considers at most eight unresolved two-pad signal nets with no track or via. It rebuilds tap candidates on a local grid with 4 mm margins and at most 1.2 million cells. Forward pitches are 75 and 50 µm, followed by reverse 75 and 100 µm attempts. If needed, a bounded search moves one nearby foreign via and follows its attached traces. Preserve its pad groups and the plane guard, then require a connected target and another plane check before accepting the displacement. Inferred pairs, clocks and compiled length groups are protected.
* `--p6-thermal-bridge` tries straight axial and diagonal connections up to 1.5 mm between an isolated thermal island and independently anchored copper on its own layer. Exclude pad shortcuts, preserve plane partitions and reject new predicted thermal failures. A synthetic fixture has a narrow slot that admits a trace but blocks zone fill. The same fixture with a closed slot or prohibited layer retains its original copper.

## Diagnostic controls

Use the [Wave 8.7 commands](wave87.md) with both switches passed through `--router-arg`. Use a fresh output stem for every run. Compare each result with the matching Wave 8.7 board after KiCad refill, including net copper, locks, lost pad groups and thermal UUIDs. No timing comparisons from trace runs.

The first portfolio pilot retained three opens and four thermal errors. An exploratory run without via pinning and with soft crossings, alternative bends and pair protection produced identical copper. This combined change cannot isolate the effect of any individual option.

The retry generated the maximum 16 tap candidates on both ends of /USB_PG_N at both pitches. That count does not imply a valid escape. The last A* searches closed just 16 cells at 75 µm and 38 at 50 µm. Four legal neighboring-via moves still failed to connect the net. The corresponding 75 µm /R_Y attempt closed 420,001 cells, consistent with hitting the 420,000 expansion cap. Its finer grid exceeded the allocation limit. The current diagnostic does not distinguish every failed search from geometry rejection.

## Directional evidence

The final portfolio retry on identical 75 µm grids closed 16 cells forward and 170,701 in reverse on /USB_PG_N. On /R_Y the counts were 420,001 forward and 149 in reverse. These counts describe the last search generation, not all expansions over retries. Both pairs indicate a narrow reachable region at one terminal under the final copper state. The data do not establish which individual object is responsible.

Via relocation now rejects incomplete neighboring pad groups and off-center branches outside the tracked attachments or their retained endpoint continuations. Tests exercise successful relocation, rollback behind an impassable wall, protected neighbors and an off-center contact. The 50 µm allocation limit falls back to the finest grid that actually fit.

Next compare each failed end against the same grid with only fixed copper, then reserve a verified exit before other nets consume it. Do not rank all short or long nets differently based on the directional counts alone.

## Release controls

| Strategy | Opens | Thermal errors | Drill overlaps | Vias | Wire mm |
|---|---:|---:|---:|---:|---:|
| Eight-iteration portfolio | 3 | 4 | 0 | 463 | 2311.211 |
| split_plane_6 | 6 | 5 | 0 | 451 | 2131.773 |

One final serial run per configuration. Both failed clean pass. No other KiCad errors, net copper changes, lock changes, lost pad groups or changed thermal identities relative to the respective Wave 8.7 controls. Neither accepted a bridge. The fixed strategy repeated the directional disparity on /USB_PG_N with 18 versus 156,456 closed cells at 75 µm. Final checks passed with 332 Rust tests, 132 Python tests, formatting and Clippy.
