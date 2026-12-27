# Waves 7.1 and 7.2 — thermal feedback and row access

**Decision.** Keep assigned access as the default. The best thermal count in this experiment hides new disconnected nets. Do not promote the cost field or the access fallback. These are development boards, not a speed suite.

## Power board

Run the KiCad wrapper with the prepared unrouted input and its original project and rules, zone refill, drill audit, --allow-drc-fail, a unique output and --report-json. All runs below had zero overlapping drills and zero non-thermal errors. All failed clean pass.

For the first eight runs use one thread, one policy arm, no window optimization, 13 fixed rounds and cross --p6c-fair-pass2=true/false with presence/absence of --no-island-stitching. The two arms are independently fixed using --policy-arm. No change in counts or length within either arm was observed. This does not establish identical copper.

| Arm | Runs | Opens | Starved | Stitches on / off | Wire mm |
|---|---:|---:|---:|---:|---:|
| split_plane_6 | 4 | 6 | 5 | 24 / 0 | 2131.773 |
| metal_assisted_dogbone | 4 | 8 | 6 | 21 / 0 | 2090.625 |

Keep split_plane_6 fixed. For the targeted runs supply five 2.5 mm focus windows centered on the affected pads from the initial DRC. This also changes the focus input, so comparisons across the two groups do not isolate cost.

| --thermal-exit-cost | Focus | Opens | Starved |
|---|---|---:|---:|
| 0 | none | 6 | 5 |
| 120 | none | 9 | 2 |
| 400 | none | 9 | 2 |
| 45 | pads | 4 | 6 |
| 120 | pads | 10 | 3 |

Restore the normal portfolio and vary only --router-arg=--p6-access=MODE. The selected arm can change. Binary SHA-256 942830b8d7c84a7dc61a8e07c3d305e51553cbb2e0e6156641c07f36926b7816.

| Access | Runs | Arm | Opens | Starved | Vias | Wire mm |
|---|---:|---|---:|---:|---:|---:|
| assigned | 1 | split_plane_6 | 6 | 5 | 451 | 2131.773 |
| ports | 1 | split_plane_6 | 3 | 3 | 482 | 2263.861 |
| off | 3 | split_plane_8 | 3 | 1 | 473 | 2278.221 |

The off runs took 25.912, 25.835 and 26.246 seconds in the router. A second KiCad refill on the first pair showed two new opens on /RR_F and /LX. /CHG_GATE remained open. U5 pad 10 remained starved. The assigned run had two opens on /SCL and one each on /USB_PG_N, /CHG_GATE, /R_P and /RR_C. The count-only retry selected off. Replaying both DRC reports through the final per-net guard rejects that swap. The guard checks counts per named net and error class. It cannot prove the same pad remains connected within a net.

On the other local boards, off gave 0 opens on bunny_mainboard and 1 on crabby_face, both with zero errors and overlaps. Assigned passed crabby_face with the thermal retry enabled and did not trigger a retry. The full retry costs a second router call plus import and validation. Report both attempts even when discarded. No timing claim from the retry experiment.

Local run directories under benchmarks/runs are w71-stitch, w71a, w71b, w71c, w71d and w71e. Private layouts and raw coordinates stay local.

## DDR5 testbed

On the previous routed layout, a geometric screen of three axial sites and their leads found foreign vias blocking all three at 11 of the 12 open J1 endpoints. The screen counted 15 distinct blocking vias. This is post-route evidence, not proof of what blocked the original search. The new synthetic test inserts a via after candidate generation and checks that one jog survives exact DRC. The experiment requires at least one initially legal axial candidate and only handles one-sided, axis-aligned rows.

With the same wrapper and antmicro_ddr5_testbed, pass the indicated switch via --router-arg. Local runs w72a and w72b used SHA-256 3e3c9dff952e3476c17bc32201ae85e47bc206c3541cbc7054a38af5192794db. Initial runs had zero errors and overlaps. None passed.

| Switch | Opens | Vias | Wire mm | Newly open nets versus assigned |
|---|---:|---:|---:|---|
| --p6-access=assigned | 12 | 280 | 899.523 | — |
| --p6-row-jogs | 7 | 272 | 927.977 | TDQS_P, DQ6, CA4, CA13 |
| --p6-access=ports | 11 | 260 | 914.298 | CA12, CA10, CA8, CA4, CA0, CA11, DQ2, DQ0, LBDQS |
| --p6-rows=false | 5 | 241 | 988.965 | CA10, CLK_P, CA13 |
| --p6-access=off | 8 | 223 | 932.485 | VDD, DQ6, CA4, DQ2, CA1, DQ0 |

The assigned reference had three GND opens and one each on CS_N, TDQS_N, CA6, DQ7, DQ4, DQ1, DQ3, DQS_P and OTD_CA_A. DQS_P and DQ7 persist with jogs and rows disabled. Treat these modes as independent experiments. A lower total can hide a clock regression, so the next experiment must preserve existing connections during local repair.

Two more serial repetitions per mode reproduced all seven jog opens and all five row-disabled opens by name after a second KiCad refill. All six reports had zero errors and overlaps. Router times were 12.619, 12.642 and 12.677 seconds for jogs and 9.009, 8.543 and 8.976 seconds with rows disabled. Neither mode satisfies connectivity preservation. These are diagnostic times on incomplete boards.

## Verification and blocker accounting

In w72c the final wrapper skipped the retry on the clean face board. On the power board it rejected the 3/1 candidate, reported the two increased open counts by name and retained the 6/5 baseline. Concurrent compilation makes these two runs unsuitable for timing.

The w72d replay counted actual conflicting via sites within the winning arm's crossing checks. A site is keyed by net, center and normalized layer span. A rejected path can touch several sites, and the same site can occur on several paths. Fixed and protected sites are included. These are not counts of movable vias or a replay of the three-site axial screen.

| Configuration | Rejected candidates with via conflicts | Distinct via sites | Opens |
|---|---:|---:|---:|
| Assigned | 52 | 78 | 12 |
| Jogs | 34 | 53 | 7 |
| Rows disabled | 23 | 54 | 5 |

Each replay reproduced the corresponding initial counts with zero DRC errors and overlaps. Before moving a via, isolate candidates with one movable blocker and no fixed conflicts. Verify every attached segment and the prior pad partition on both nets.

## Wave 7.2 follow-up — what a blocked candidate means

Window V2 already attempts a transactional shove before passing a blocked path to the crossing repair. A failed shove rolls back. The new `window_opt_shove_diagnostics` separates two views. The `failed_*` entries give the final reason returned by the shove attempt. The via categories classify remaining direct conflicts at the later crossing step. Never sum across these views. A single unprotected via in the raster can still have fixed attached traces. The external harness retains these diagnostics and the distinct-site count.

In w72e on the assigned DDR5 testbed, 45 of 52 via-blocked paths encountered multiple vias. Seven encountered one unprotected foreign via and additional traces. None encountered only one via. The default reported 44 displacement failures, five budget failures and three fixed failures. With `--p6-alternate-bend` the respective counts were 37, five and ten. Both runs ended at 12 opens, zero errors and overlaps, 280 vias and 899.523 mm. The alternative tries the axial leg first only after all original via sites fail locally. It shares the query budget and does not backtrack a later cascade failure. It passed a synthetic repair and rollback test but showed no board-level benefit here.

In w72f, `--p6-window-pin-vias` retained foreign via obstacles during the soft CPU and Metal raster search. Same-net drill bans can still be released and subsequent shoves can move vias. The exact crossing check still reported 33 paths with multiple via conflicts and ten with one via plus tracks. The paired control repeated the 45/7 split. A second KiCad refill on all four layouts confirmed the same twelve opens by net as the assigned reference. Neither change is promoted. The next diagnostic should distinguish a conflict on a grid path from a conflict added during endpoint splicing or path conversion. Compare each path before and after those operations with the same live DRC snapshot.

## Wave 7.2 — distinguishing raster conflicts from pad connections

For each blocked V2 open candidate in the opt-in pin mode, the audit emits copper from the original grid steps and compares foreign via IDs with the converted path after a failed transaction rolls back. The two queries use the same live DRC state. The conversion stage includes pad leads, access vias, endpoint snapping and collinear merging. These are counts of candidates, not unique vias. The audit costs extra DRC work. Do not use these runs to claim a speedup.

On the DDR5 testbed, w72g1 kept the old pin behavior and enabled the audit. Of 43 blocked candidates for split_m1_fast, 25 first encountered foreign vias during conversion (19 CPU, six Metal). Another 13 Metal candidates acquired additional conflicting via IDs and five already had grid conflicts without new IDs. Metal seeds may reopen blocked endpoints. Screening both backends against the fixed raster and the via clearance of physical leads before seeding addresses both failure modes. If several leads share a cell the filter conservatively excludes it when any fails. A plain terminal followed immediately by a layer change can still select access geometry. The final exact check remains necessary.

In w72h the full portfolio switched from split_m1_fast to metal_assisted_dogbone. Opens fell from 12 to 10, but CA12, CA10, CA8, CA4 and CA0 were newly open against the default. Keep the change behind `--p6-window-pin-vias`. No global promotion.

For w72i, run the wrapper with `--portfolio 1 --router-arg=--p6-window-pin-vias --router-arg=--policy-arm=ARM`, keeping the same DSN preparation and project. Compare the audit-only binary to the screened binary on each arm. With split_m1_fast both left the same 12 opens. The screened run had 22 blocked paths without foreign via hits and 18 blocker-limit rejections. With metal_assisted_dogbone, three accepted windows closed CA6 (J1.169), CA11 (J1.183) and CA5 (J1.193). The screened arm left 10 opens versus 13, with 290 versus 272 vias and 967.923 versus 915.101 mm wire. The 21 blocked paths had no foreign via hits. Fifteen candidates exceeded or failed the segment-count gate. No run achieved a clean pass.

Two more serial pairs (w72j, order reversed for the second pair) reproduced the dogbone result. All three screened runs had ten opens, three accepted windows, zero errors and no drill overlaps. All three controls had thirteen opens, zero accepted windows, zero errors and no overlaps. Comparing the second KiCad refill by item description and position showed no new open in any **same-arm** pair. The prepared input had no tracks or vias, so this is not a locked-copper test.

Each same-arm comparison changed eight nets. The KiCad track/via multiset gained 147 objects and lost eight. Besides the three repaired nets, CA3, CLK_P, DQ5, TDQS_N and TDQS_P changed. In the last pair CLK_P increased from 15.474 mm and five vias to 18.596 mm and seven vias while CLK_N stayed at 20.158 mm and two vias. Both TDQS nets gained two vias. Planar lengths omit barrel delay. Check explicit pair definitions and protect sensitive neighbors before expanding rip-up. The comparison with the default portfolio still fails connectivity preservation.

## DDR5 neighbor protection in V2

The prepared testbed's router report contains no active compiled differential pairs or length groups. KiCad project defaults alone did not populate those lists. The opt-in `--p6-window-guard-pairs` adds both members of inferred pairs and clock-tagged nets to the protected neighbors once per V2 optimizer pass. It never imports guessed skew or impedance rules. Open targets may still route themselves. Explicit compiled pair restrictions remain in force. The same neighbor set applies to rasterization, shove cascades, crossing repair, thermal and plane-cut candidate selection. Later polishing is outside this guard.

Use KiCad Python to audit the exported board against the same-arm reference before the local repairs. The check compares a multiset of track endpoints, widths, layers, lock states and via centers, spans, diameters and drills. Segment direction is ignored. Arcs are tessellated by the existing board reader. The check covers track and via geometry only. It does not measure pair coupling, impedance, electrical delay or zone connectivity.

```sh
/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/Current/bin/python3 \
  benchmarks/check_net_copper.py reference.kicad_pcb candidate.kicad_pcb \
  --protect CLK_P CLK_N DQS_P DQS_N TDQS_P TDQS_N
```

Exit 2 indicates missing reference copper for a requested net or invalid arguments. Exit 1 indicates changed protected geometry or an execution error. Inspect stderr on failure. A passing geometry check alone cannot certify connectivity.

In w72l, three alternating pairs used the same binary and pinned dogbone arm with terminal screening. Compare all six exports with the w72i audit-only dogbone reference. Each retained the same ten open endpoints by item description and position after refill, closed CA6, CA11 and CA5, and had zero errors and overlaps. With protection disabled, CLK_P, TDQS_N and TDQS_P changed in all three trials. With protection enabled, the six requested nets passed the geometric check in all three trials. Changes were confined to CA6, CA11, CA5, CA3 and RESET_N. Guarded runs used 284 vias and 964.134 mm versus 290 vias and 967.923 mm unguarded. RESET_N grew from 9.359 to 9.462 mm in the initial guarded trial. No electrical compliance claim follows.

The extra auto-selection run chose dogbone and still introduced CA12, CA10, CA8, CA4 and CA0 opens relative to the old default. Its cross-strategy geometry check failed closed with exit 2 because the old default had no DQS_P or TDQS_N copper. This guard protects neighbors during local repairs and does not freeze geometry across independent routing strategies. Keep both switches opt-in.

## Wave 7.2 — crossing blocker diagnostics and opt-in soft-crossing search

To separate empty-blocker rejections from over-budget crossings and track distinct displaced nets, `Crossing::reroute` now always records `crossing_zero_blockers`, `crossing_over_budget`, `crossing_over_budget_segs`, `crossing_over_budget_nets`, `crossing_attempted`, `crossing_attempted_nets` and `crossing_accepted_nets` inside `window_opt_shove_diagnostics`.

The opt-in `--p6-window-soft-cross` switch keeps `blocks.fixed` hard-blocked during the V2 `soft` pass while applying soft penalties to movable foreign copper on both backends (`METAL_SOFT_CELL_PEN = 120`, `METAL_SOFT_VIA_PEN = 400` in `pack_window_costs`, alternating CPU `SOFT_CELL_MODE = { enter: 120, stay: 120, via: 400 }` and `SOFT_CROSS_MODE = { enter: 200, stay: 18, via: 400 }`), capping unique GPU candidates to 3 so CPU soft variants inspect at least 3 of the 6 slots. Alternating modes address dense track bundles where adjacent clearance halos merge into one contiguous stamped region, preventing per-crossing `enter` from counting only the first edge.

In `w72m` (frozen release binary SHA-256 `22cdeff2713ff3203ac561c336462045c13c5e0b19b495935ce9641153064fe2`), five serial DDR5 runs with `--p6-window-pin-vias --p6-window-guard-pairs`, `--allow-drc-fail` and a second KiCad refill DRC showed:

| Run | Arm | Opens | Errors / Overlaps | Vias | Wire mm | `wo` accepted / attempted | `wo` ms | `over_budget` (segs / nets) | `attempted` (nets) | `ripup_failed` | `drc_conflict` |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| split-ctrl1 | split_m1_fast | 12 | 0 / 0 | 280 | 899.523 | 0 / 11 | 755.11 | 11 (102 / 57) | 0 (0) | 0 | 3 |
| split-soft1 | split_m1_fast | 12 | 0 / 0 | 280 | 899.523 | 0 / 11 | 970.04 | 5 (37 / 19) | 5 (14) | 5 | 14 |
| dogbone-ctrl1 | metal_assisted_dogbone | 10 | 0 / 0 | 284 | 964.134 | 3 / 11 | 799.83 | 5 (38 / 19) | 4 (7) | 4 | 19 |
| dogbone-soft1 | metal_assisted_dogbone | 10 | 0 / 0 | 284 | 964.788 | 3 / 11 | 828.20 | 3 (17 / 8) | 7 (9) | 7 | 36 |
| auto-soft1 | metal_assisted_dogbone | 10 | 0 / 0 | 284 | 964.788 | 3 / 11 | 830.38 | 3 (17 / 8) | 7 (9) | 7 | 36 |

All five runs had `crossing_zero_blockers = 0`, `deadline = 0` and zero DRC errors or drill overlaps. On `split_m1_fast`, `check_net_copper.py` reported `changes: {}` versus `split-ctrl1` (`missing_reference_copper: ["DQS_P", "TDQS_N"]`, exit 2 because `split_m1_fast` leaves both unrouted; second-refill DRC differed only in 3 pad-vs-track representative labels at identical coordinates). On `metal_assisted_dogbone`, `dogbone-soft1` matched all 10 second-refill open endpoints (`+0 -0`), passed `check_net_copper.py` on `CLK_P`, `CLK_N`, `DQS_P`, `DQS_N`, `TDQS_P` and `TDQS_N` with `protected_changes: []` and `missing_reference_copper: []`, and changed only `CA3` (`-0.18587 mm`), `CA5` (`+0.942133 mm`) and `RESET_N` (`-0.103099 mm`, back to `9.358721 mm`). `auto-soft1` ran 4 portfolio arms, selected `metal_assisted_dogbone`, matched `dogbone-soft1` metrics and copper multiset (`changes: {}`, exit 0; second-refill DRC differed in 1 GND label at `(151.923, 98.699)` / `(153.173, 98.699)` due to segment ordering).

Keep `--p6-window-soft-cross` opt-in. It cut `crossing_over_budget` sharply on both arms (`11 -> 5` / `102 -> 37` segs on `split_m1_fast`, `5 -> 3` / `38 -> 17` segs on `metal_assisted_dogbone`) and unlocked crossing attempts (`0 -> 5` and `4 -> 7`), but every crossing attempt still failed inside `reroute_blocker` (`ripup_failed = 5` and `7`, with `drc_conflict` rising `3 -> 14` and `19 -> 36`). The next step instruments `reroute_blocker` to isolate why those displaced-segment reroutes fail.

## Wave 7.2 — rip-up diagnostics and opt-in same-net chain coalescing

In `w72n` (binary SHA-256 `4c704363c267d3067495cf78315342311b3230836799825870188bf25e2f1d69`), zero-behavior-change diagnostics (`ripup_multi_seg_same_net`, `ripup_shared_vertex`, `ripup_endpoint_blocked`, `ripup_snap_blocked`, `ripup_metal_drc`, `ripup_metal_no_path`, `ripup_cpu_drc`, `ripup_cpu_no_path`) matched `w72m` identically on both arms and isolated the failure mechanism:

| Run | `crossing_attempted` | `multi_seg_same_net` | `shared_vertex` | `endpoint_blocked` | `snap_blocked` | `metal_drc` / `no_path` | `cpu_drc` / `no_path` |
|---|---:|---:|---:|---:|---:|---:|---:|
| split-soft1 | 5 | 5 | 5 | 5 | 0 | 12 / 2 | 0 / 5 |
| dogbone-soft1 | 7 | 7 | 12 | 7 | 0 | 28 / 0 | 5 / 2 |

On all 12 crossing attempts across both arms, `ripup_multi_seg_same_net` and `ripup_endpoint_blocked` matched `crossing_attempted` (`5/5` and `7/7`). Note that `ripup_metal_drc` counts per rejected Metal batch candidate (up to 4 per span), whereas `ripup_cpu_drc` and `ripup_*_no_path` count at most once per `reroute_blocker` call, and a Metal `Err` also leaves `metal_had_path = false`. `ripup_shared_vertex` counts same-net segment pairs sharing `(x, y)` within `1_000` nm.

The opt-in `--p6-window-merge-chains` switch (`window_opt/chain.rs`) coalesces removed same-net segments across pure degree-2 interior vertices (matching net, layer and width; no surviving segment, via or pad attached within `1_000` nm) into outer-endpoint spans before rerouting. All diagnostics above remain always-on.

In `w72o` (frozen release binary SHA-256 `38457894915bbc526c66439095a91b8a5a0c93cbfdbb3fec2f0dc4e109487b1a`), all runs kept `--p6-window-pin-vias --p6-window-guard-pairs --p6-window-soft-cross`, `--allow-drc-fail` and a second KiCad refill DRC:

| Run | Arm | Opens | Errors / Overlaps | Vias | Wire mm | `wo` accepted / attempted | `wo` ms | `chains_merged` | `endpoint_blocked` | `metal_drc` / `cpu_drc` | `metal_no_path` / `cpu_no_path` | `accepted_nets` |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| split-ctrl1..3 | split_m1_fast | 12 | 0 / 0 | 280 | 899.523 | 0 / 11 | 919.03 / 944.49 / 948.55 | 0 | 5 | 12 / 0 | 2 / 5 | 0 |
| split-merge1..3 | split_m1_fast | 11 | 0 / 0 | 283 | 912.882 | 1 / 11 | 925.91 / 933.40 / 957.49 | 6 | 0 | 0 / 0 | 4 / 4 | 3 |
| dogbone-ctrl1 | metal_assisted_dogbone | 10 | 0 / 0 | 284 | 964.788 | 3 / 11 | 831.71 | 0 | 7 | 28 / 5 | 0 / 2 | 0 |
| dogbone-merge1 | metal_assisted_dogbone | 10 | 0 / 0 | 283 | 963.366 | 3 / 11 | 916.64 | 11 | 0 | 0 / 0 | 5 / 5 | 1 |
| auto-merge1 | metal_assisted_dogbone | 10 | 0 / 0 | 283 | 963.366 | 3 / 11 | 913.02 | 11 | 0 | 0 / 0 | 5 / 5 | 1 |

`split-merge1..3` reported `912.882` mm in `stats.total_wirelength_mm` (`912.881` mm in `router_metrics.total_wirelength_mm`, `0.001` mm rounding). On `split_m1_fast`, three alternating serial pairs (`ctrl1/merge1`, `merge2/ctrl2`, `ctrl3/merge3`) reproduced `12 -> 11` opens and identical copper multisets (`changes: {}` across repeats) with `deadline = 0`, closing `DQ1` (`Pad 192 [DQ1] of J1` <-> `Pad C9 [DQ1] of U1`, `12.968009 mm`, `3` vias). Dropping `ripup_endpoint_blocked` to `0` once chains merged confirms the blocked endpoints in `w72n` were the shared interior vertices. `drc_conflict` dropped `14 -> 2` and `ripup_failed` dropped `5 -> 4`. Second-refill DRC showed zero newly open signal nets (only same-coordinate GND track-vs-pad representative labels at `(143.423, 98.699)` / `(145.173, 98.699)` and `(151.923, 98.699)` / `(153.173, 98.699)`). `check_net_copper.py` showed changes confined to `DQ1`, `CA3` (`+0.094689 mm`, `4` vias), `CA5` (`+0.200866 mm`, `3` vias) and `CA7` (`+0.094689 mm`, `3` vias), with `protected_changes: []` (`missing_reference_copper: ["DQS_P", "TDQS_N"]`, exit 2).

On `metal_assisted_dogbone`, `ripup_endpoint_blocked`, `ripup_metal_drc` and `ripup_cpu_drc` all dropped to `0` (`drc_conflict: 36 -> 3`, `ripup_failed: 7 -> 5`), but net opens stayed at `10` (`-1` via, `-1.422 mm` wire). `check_net_copper.py` (`protected_changes: []`, `missing_reference_copper: []`, exit 0) and second-refill DRC revealed a same-arm swap: closing `CA8` (`20.740949 mm`, `5` vias, displacing `CA2` by `0.000000 mm`, `4 -> 2` segs) coincided with `CA6` staying open (`22.162512 mm`, `6` vias -> `0`) and `crossing_over_budget` rising `3 -> 8` (`17 -> 46` segs); JSON reports do not log per-window net names to prove window ordering directly. `auto-merge1` matched `dogbone-merge1` metrics, DRC endpoints (`+0 -0`) and copper multiset (`changes: {}`).

Keep `--p6-window-merge-chains` opt-in. Remaining failures inside `reroute_blocker` are purely `ripup_metal_no_path` / `ripup_cpu_no_path` (`4` on `split_m1_fast`, `5` on `metal_assisted_dogbone`). The next step investigates those remaining unreachable outer-endpoint reroutes and the `CA6 <-> CA8` window ordering interaction.
