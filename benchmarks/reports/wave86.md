# Wave 8.6 — minimum spoke count at access selection

The two earlier scoring variants split connected pad groups. This experiment keeps the existing candidate list and tests one physical threshold. Only a **foreign** via or escape trace predicted to leave fewer than the required number of static spokes incurs a cost. A pad already below the threshold is excluded. A stable sort retains prior order at equal cost. Outer pours use the same raster and thermal geometry as the island model. No named pads or board profiles enter the algorithm.

The estimate is local to initial access assignment. It cannot certify connection to the main island, account for later copper, or guarantee that A* uses the assigned exit. Two individually safe escapes can together starve a pad. The regression test exercises this case with three usable spokes and a two-spoke minimum.

## Reproduction

Use an unused ID, a release binary and the KiCad Python interpreter. Run each command separately so a regression in the count audit does not skip the identity check.

```sh
python3 benchmarks/paired_controls.py --mode thermal-minimum --policy-arm split_plane_6 \
  --run-id "$ID" --router-bin target/release/kicad-router --repeat 3 benchmarks/local_boards/crabby_1s
python3 benchmarks/check_controls.py "benchmarks/runs/$ID"
"$KICAD_PYTHON" benchmarks/check_pair_pads.py "benchmarks/runs/$ID"
```

The pad audit compares all pad groups by UUID after refill, reports the number of nets with changed track or via geometry, and rejects changes to locked copper between the two outputs. Locked copper must still be checked separately against the input for release qualification.

## Observations

In w86-minimum-a the three alternating pairs produced identical track and via inventories across 129 named pad-bearing nets, with no lost pad groups, changed locks or newly starved sites between arms. Every run had 6 opens, 5 thermal errors, no other DRC errors, zero overlapping drills, 451 vias and 2131.773 mm wire. Both arms failed all three clean passes. The control median was 24.493 s and the candidate median 24.537 s. No clean speed ratio exists. This is a negative result for the static assignment heuristic on this strategy.

A separate instrumented build records thermal_penalized_candidates before assignment and thermal_assignment_at_risk after joint selection. The latter is absent or null when the check was not performed. It describes selected exits before port generation, not the eventual board.

The additional fixed-arm run (local w84/minstats.json) recorded zero penalized candidates and zero predicted jointly starved sites, while KiCad still reported five thermal errors. This rules out cost magnitude as the reason for the unchanged result in that run. It does not distinguish static starvation, same-net copper, subsequent routing or loss of island support.
