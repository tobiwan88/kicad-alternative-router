# S+ implementation plan

**Decision after Wave 6D.** Keep the current binary as a reproducible candidate. Block further default promotion until the thermal regression is resolved. Preserve the existing off switch and the high-speed opt-in. The [measured baseline](../benchmarks/reports/wave6d.md) and [research notes](wave6d-research.md) explain the starting point. This plan supersedes the example corpus and verification procedure in ADR-001 sections 4–5.

## What S+ will mean

S+ is a proposed project release target. The current EE heuristic ends at A+. It cannot certify manufacturing, impedance, timing or EMC. Keep three independent records.

1. **Correctness.** Freeze eligible boards by revision and family before tuning. Their original layout must pass KiCad refill with all rules and the drill audit. Require 3/3 clean passes per eligible board, no dropped or altered nets, no modified locked copper or missing project rules. Each pass requires zero unconnected items, KiCad errors and drill overlaps. Record warnings separately. On inherited-error boards publish raw counts, location-aware differences and opens separately. No subtractive clean pass.
2. **Board quality.** Require zero unexplained via-in-pad hits after pad shape, layer and explicit exceptions are checked. Verify plane continuity, paired endpoints, coupling, gap, skew and length limits where specified. Require evidence for each applicable rule. Mark missing timing or stackup data unknown. Initial engineering limits for clean pairs are at most 10% more vias and 5% more wire than the frozen clean reference per board. A zero reference allows zero. Compare like-for-like plane and stitching policies and publish total and signal-only counts. These limits are proposed review thresholds.
3. **Performance.** Keep the original ≥10× geometric mean of per-board median process-time ratios on equal DSNs, no tier-1 slowdown, and no loss of clean-pass rate. Use three or more alternating cold processes per arm at 240 s each. Require at least two independent families per tier (small 2L, medium 4L, dense BGA) with clean results from both routers on every repetition of the frozen speed suite. A timeout blocks that suite's claim. Report all attempts and coverage, and separately report time to a valid KiCad board. Track peak RSS, normalized SES determinism and CPU/Metal dispatch cost before release. Never infer GPU speedup from portfolio time.

No aggregate score can override a failed condition. Today the project misses all three release gates. A passing control audit alone only indicates no measured regression on its checked counts.

The follow-up two-layer DSN check (w7-gate-smoke, same a92c5a4 router) passed three times per arm. Median process times were 0.588 s and 1.703 s for Wave 6D and Freerouting respectively, a 2.90× ratio. Via counts were 28 and 12 on every run. The candidate fails the via budget even on this clean board. The prior 2.72× result is a separate sample.

## Review after Waves 7.1 and 7.2

The [thermal and DDR5 ablations](../benchmarks/reports/wave71.md) leave both gates open. Disabling access reached the thermal count target but broke previously connected nets and lost a clean control. DDR5 row changes introduced new opens including CLK_P in the lowest-count variant. Keep both changes opt-in. Track open counts per net in addition to totals. A net with unknown identity blocks automatic acceptance of a remaining open.

For the next wave, start with the assigned layout. Extract one blocked endpoint and its actual via owner. Change only that neighborhood, check the displaced net and every previously connected neighbor, then refill and compare KiCad findings. Record rollback reasons. Start with DQS_P and DQ7 on DDR5 and U5 pad 10 on the local power board. A full reroute is a diagnostic control, not evidence that local repair works.

### Follow-up on local repairs

The [fixed-arm test](../benchmarks/reports/wave71.md#wave-72--distinguishing-raster-conflicts-from-pad-connections) closed three J1 connections in three paired trials. The selected portfolio still introduces five new opens relative to the default. Keep 7.2 open. The [neighbor guard](../benchmarks/reports/wave71.md#ddr5-neighbor-protection-in-v2) preserved CLK, DQS and TDQS track and via geometry across three fixed-arm trials. The testbed supplies no compiled pair groups. Retain the guard as opt-in and check RESET_N changes before allowing more displacement. Crossing diagnostics now separate zero-blocker rejections from over-budget crossings and track distinct displaced nets; opt-in `--p6-window-soft-cross` cut over-budget crossings in `w72m` (`11 -> 5` on `split_m1_fast`, `5 -> 3` on `metal_assisted_dogbone`) with zero errors, zero overlaps and no protected-net mutations, but left opens unchanged because all crossing attempts (`5/5` and `7/7`) failed inside `reroute_blocker`. Follow-up diagnostics (`w72n`) matched `ripup_multi_seg_same_net` and `ripup_endpoint_blocked` on all 12 failures (`5/5` and `7/7`). In `w72o`, opt-in `--p6-window-merge-chains` eliminated `ripup_endpoint_blocked`, `ripup_metal_drc` and `ripup_cpu_drc` on both arms (`-> 0`), confirming the blocked endpoints were the merged interior vertices; it reproducibly reduced `split_m1_fast` opens from `12` to `11` across three alternating pairs (closing `DQ1`, zero errors/overlaps/protected changes), and on `metal_assisted_dogbone` swapped `CA6` for `CA8` (`10` opens unchanged, `-1` via, `-1.422 mm` wire). Keep both switches opt-in; next target the remaining `ripup_metal_no_path / ripup_cpu_no_path` failures (`4` and `5`) and the `CA6 <-> CA8` window interaction. Repeat both same-arm and portfolio comparisons with KiCad refill, endpoint identities and per-net copper changes.

## Work order

| Step | Experiment and owner | Exit check |
|---|---|---|
| 7.0 Evidence | Benchmark owner checks paired completeness, CLI status, rule files, position-aware DRC identity, and consistent metadata. Compare standalone DSN and KiCad roundtrips. | Missing data blocks promotion. Explain why the local face board passes only in the full workflow. |
| 7.1 Thermals | Geometry owner decouples island connectivity, risk scoring and stitching. Freeze arm, rounds and pre-stitch copper. Evaluate stitching on/off × fair repair on/off with identical inputs. Refill after each edit. Distinguish spokes into orphan islands from too few spokes. | Local power board ≤6 opens, ≤1 starved thermal, zero other errors or drill overlaps for three runs. No lost clean pass. Then target all zero. |
| 7.2 DDR5 | Routing owner traces each of the 12 open links at J1. Split three grounds, two resistor links and seven BGA links. Count unique blockers, then trial one movable via and its attached traces with transactional rollback. | First <12 opens and zero errors, no lost foreign-net connectivity or moved locks. Then zero opens. Count rejected candidates separately from distinct vias. |
| 7.3 H616 | Pair owner separates eight last DRC rejections, four endpoint failures and one geometry/polarity failure. Reserve paired exits at both ends, then plan one byte lane with via capacity and order. Feed compiled pair membership into the 3W estimator. | First one connected, gap- and skew-compliant pair without regressions. Report actual coupled length, eligible pairs and all fallback reasons. A 50% coupled flag or more bumps alone cannot pass. |
| 7.4 Quality | Independent reviewer audits via placement, stitch count, return paths and detours. Compare via reduction after connectivity stabilizes. | Hold any unexplained via-in-pad or rule violation. Recheck locked copper, partitions and KiCad refill after polishing. |
| 7.5 Speed | Performance owner profiles CPU-only and Metal on identical accepted routes. Calibrate dispatch only where the trace shows a gain. | Complete the frozen speed suite and quality limits above. Defer ML until an ablation beats deterministic scheduling on unseen families. |

At each step the lead fixes one hypothesis, corpus, baseline and budget. A subagent investigates the failure, a second checks the experiment independently. Use disjoint implementation scopes. Run benchmarks serially on one machine. The lead repeats acceptance tests, records rejected experiments and integrates only passing changes. A failure returns to the responsible step. Never tune on release holdouts.

## What to borrow conceptually

- [Freerouting 2.6](https://github.com/freerouting/freerouting/releases/tag/v2.6.0) and its [architecture](https://github.com/freerouting/freerouting/blob/master/docs/architecture.md) motivate explicit fanout, connection and post-route budgets. Log repeated displacement of the same nets and check whether each pass improves the incumbent. Keep GPL code outside this workspace.
- [KiCad 10 interactive routing](https://docs.kicad.org/10.0/en/pcbnew/pcbnew.html) distinguishes movable obstacles from locked copper and offers separate pair and skew operations. Use it as a behavioral reference. It is interactive, so there is no comparable unattended time here.
- [tscircuit](https://github.com/tscircuit/tscircuit-autorouter) motivates capacity-aware planning. Test corridor occupancy and bus order on J1 before spending more search iterations. A different JSON problem model cannot validate KiCad DRC.
- [Whole-route bus planning](https://arxiv.org/abs/2610.35601) suggests choosing crossing order and via sites jointly. Evaluate one lane group first. Published bus subsets do not measure whole-board completion.

## Control corpus and cadence

`python3 benchmarks/prepare_controls.py` prepares pinned CERN-OHL-P-2.0 hardware locally. Check the original before testing a router. Keep external files and private boards ignored. These findings use KiCad 10.0.7 and the physical drill audit.

| Source | Layers | Original opens / errors / overlaps | Use |
|---|---:|---:|---|
| [TankSync RX](https://github.com/gargsrishtii/TankSync-rx/tree/11ca70b93509c3802f741c999d5f27fcdc40c441) | 2 | 0 / 0 / 0 | Blind holdout |
| [TankSync TX](https://github.com/gargsrishtii/TankSync-tx/tree/3043a4e48ea93c8225e2f961ca4daa62429c8dca) | 2 | 0 / 0 / 0 | Same family as RX, count once |
| [Raiden S0-1](https://github.com/RaidenTechnology/raiden-s01/tree/6e44df155efe889aaafecf49616567ee9039c060) | 4 | 0 / 0 / 1 | Inspect physical overlap |
| [HAN RS485](https://github.com/yyberi/han-to-RS485/tree/ad8068a577112fb6657da585e3cfc6cb286e2946) | 4 | 0 / 58 / 6 | Negative control for inherited violations |
| [RP Micro](https://github.com/siderakb/rp-micro/tree/a7baf36025b974ed55b4676ad1e9f7e79f16bba1) | 2 | 0 / 13 / 0 | USB and thermal diagnosis |
| [OpenJBOD](https://github.com/openjbod/rp2040/tree/4d657ca34d95ce67ebfae65a99e9a0d66d440883) | 4 | 5 / 11 / 0 | Zone-heavy stress case |

HAN RS485 returned 0 opens / 11 errors for Wave 6D and 1 / 10 for Freerouting on all three DSN repetitions. Both fail. Reserve the TankSync family until release. Seek independent clean 4L and dense designs before expanding the speed denominator.

- Every change runs Rust format, Clippy, workspace tests and both Python suites in CI.
- Weekly on the local M4, use the [two paired commands](wave6d-research.md#paired-controls) with unique run IDs. Run `python3 benchmarks/check_controls.py benchmarks/runs/<run-id>` on each. Exit 2 means incomplete evidence, 1 means a per-run regression, 0 means no detected count regression. Review runtime and via/wire costs separately. Keep the existing failing thermal control visible.
- Before a routing promotion, compare to the last accepted binary as well as flags off. Require a second reviewer, three repetitions, original rule sidecars, and the complete 13+3 stress report. Before release, evaluate the frozen blind set once and retain every failure. A used holdout becomes a regression case for the next cycle.

## Clearance and import follow-up

[Wave 7.3](../benchmarks/reports/wave73.md) isolated a stale generated zone causing an SES via net change. Rebuild stale prepared boards and DSNs together before measuring either router. The exact-stamp option reduces total opens on three controls but adds opens on other nets. Keep it experimental. Next compare a single fixed strategy, preserve connected pads on CA4 and the power board, then repeat the portfolio gate. No speed claim on these incomplete routes.

### Wave 7.3 follow-up

The [fixed-strategy trials](../benchmarks/reports/wave73.md#w73e--final-scheduled-pass-only) support testing late local repairs. Keep global mask changes and final masks opt-in. The latter helped one DDR5 strategy in three pairs, left the second at 12 opens and did not fix the thermal regression. Next isolate the open GND endpoints and U5 pad 10 on the power board. Compare a bounded local change against the same strategy with unchanged neighbors, then recheck the full portfolio. Record final_mask_pending and actual round counts to distinguish inactive experiments from failed repairs.

### Wave 7.4a follow-up

The [U5 experiment](../benchmarks/reports/wave74.md) identified a local correction on both power-board strategies. Test integration on fresh runs, including /LX connectivity after refill. On DDR5, inspect the DQ2 via pair next to J1.195 and test a transactional reroute without displacing other signals. Neither observation closes a release gate.

### Wave 7.4b follow-up

The [wrapper retry](../benchmarks/reports/wave74.md#wave-74b--integration-in-the-kicad-wrapper) now applies the local repair to a named pad with rollback. The remaining /GND open blocks acceptance on split_plane_8. Keep the retry opt-in. Test the DDR5 J1.195 case next, with explicit DQ2 geometry and connectivity checks.

### Wave 7.4c follow-up

The [DDR5 bridge probe](../benchmarks/reports/wave74.md#wave-74c--ddr5-j1195-ground-connection) connected J1.195 without splitting prior pad groups. Integrate the guarded bypass on fresh runs and test a negative control at J1.184. Keep timing-sensitive geometry opt-in and verify complete pad partitions after refill.

### Wave 7.4d follow-up

The [bridge retry](../benchmarks/reports/wave74.md#wave-74d--transactional-bridge-retry) now closes J1.195 in the wrapper. Keep this explicit and opt-in. For J1.184, first search nearby feasible drop locations with clearance checks across all layers. Account for DQ5 and CA13 simultaneously. Compare against the accepted J1.195 board and preserve all previous pad groups and protected signal geometry.

### Wave 7.4e follow-up

The [same-side via shift](../benchmarks/reports/wave74.md#wave-74e--close-the-remaining-ground-connection) connected all DDR5 GND pads under explicit selectors. Next isolate one remaining signal path on the eight-open result. Preserve all prior pad groups, measure changes on both members of any affected pair, and validate on other strategies before promoting any default. Automatic target selection and timing validation remain open.

### Wave 7.5a follow-up

The [incremental signal experiment](../benchmarks/reports/wave75.md) reproducibly closed DQ1 and OTD_CA_A by rerouting CA5 and TEN at different pitches. Next integrate the guarded sequence with actual candidate publication, then test automatic selection of a blocking net and preserve the differential neighbors. Six opens remain on this diagnostic board.

### Wave 7.5b follow-up

The [wrapper signal sequence](../benchmarks/reports/wave75.md#w75b--publish-accepted-signal-repairs-through-the-wrapper) publishes the verified six-open candidate. Keep requests opt-in. Next use saved outputs to rank candidate blockers for the remaining signals, preserve pair geometry and compare repair cost with matched controls. The repeated KiCad launches are significant overhead.

### Wave 7.5c follow-up

The [local access screen](../benchmarks/reports/wave75.md#w75c--local-access-screening-and-dq3) identified a repeat CA5 repair for DQ3. Five opens remain. Whole-net removal failed on all six two-blocker trials. Next move only the interfering endpoints on CA4 and CA8 or DQ5 and DQ6, preserving the rest of each route. Reject changes to protected neighbors and measure cost against the same starting board. This family still fails clean pass.

### Wave 7.5d follow-up

The [coordinated escape replay](../benchmarks/reports/wave75.md#w75d--coordinated-ca6-and-dq7-escapes) closes CA6 and DQ7 on the tuned DDR5 family. Three opens remain. Keep the four manually chosen via relocations and DQ assignment diagnostic. Next test an upper-left DQ4 dogbone at U1.E3 with a local In2.Cu detour and a separate connector escape. Protect DQS_N, TDQS_P and supply vias. Before promotion, replace fixed coordinates with candidate generation and verify the CA0 pad margin, return paths and timing.

### Wave 7.5e follow-up

The [repeated DQ4 escape](../benchmarks/reports/wave75.md#w75e-repeated-shorter-path) leaves DQS_P and TDQS_N. Identify their actual mates and endpoint constraints before trying coordinated routes. Retain the VDD split rejection and measure local reference coverage. Keep the 32.766 mm DQ4 detour and the manual geometry out of default routing.

### Wave 7.5f follow-up

The [DQS_P replay](../benchmarks/reports/wave75.md#w75f--separate-strobe-pairs) leaves TDQS_N open. Keep the two pairs distinct. Start from the W75f output and replace TDQS_P and TDQS_N together. The first two-via assignment split VDD, so constrain the In4.Cu crossing and recheck all pads, plane fills and protected copper. The replay still uses manually selected geometry and fails the pair-quality gate.

## Wave 8 pivot — generalization and zero-hardcoding rule

Waves 7.4–7.5 served as constructive physical existence proofs: they demonstrated that `crabby_1s` starved thermals and `antmicro_ddr5_testbed` opens have DRC-clean, plane-preserving geometric solutions. However, board-specific coordinate replays (`ca6_escape.json`, `dqs_escape.json`, `dq4_escape.py`) and named-pad/named-net CLI wrapper retries (`--thermal-center-retry U5.10`, `--bridge-retry J1.195`, `--signal-retry CA5 DQ1`) do not generalize to arbitrary KiCad boards and add 20–30 s of external KiCad subprocess overhead.

**Hard architectural rule from Wave 8 onward:**
1. **Zero board/net/pad hardcoding.** No algorithm, test gate, or default workflow may branch on board names, footprint references, pad numbers, net strings (beyond general electrical class/pair inference), or fixed coordinates. Every change must work unmodified on any KiCad PCB.
2. **In-process Rust solving (`crates/router-cpu` + `crates/drc-check`).** Candidate generation, rip-up/reroute, plane-drop recovery, plane-island/spoke preservation, and transactional rollback (`DrcTxn`) must run inside the Rust binary in milliseconds. External `kicad-cli` / `pcbnew` runs once at the end as the independent verification gate.
3. **Reusable primitives extracted from Waves 7.2–7.5:**
   - **2L + ML short-hop via pruning** (`polish/prune_ml.rs`): prune redundant 1–3 segment layer hops on 2-layer boards as well as 3L+ boards to close the Tier-1 via-count gap.
   - **Window-optimizer inner-plane drops** (`window_opt/`): allow isolated power/ground pads covered by a same-net inner plane to solve directly as `TaskGoal::PlaneDrop` inside local repair windows instead of forcing long pad-to-pad surface detours.
   - **Transactional single-blocker net & movable-via eviction** (`window_opt/net_evict.rs`): when an open connection conflicts with movable segments or movable vias of one non-protected net (or when local interior-vertex bridging fails), evict that blocker net inside `DrcTxn`, commit the open connection, and reroute the blocker net end-to-end across all allowed layers with strict exact-partition and `WindowOracle` rollback.
   - **In-memory plane/thermal & pair-escape planning** (`plane/`, `escape/`, `diff_pair/`): guard plane-island continuity and paired escape capacity directly inside the Rust solver.

### Wave 8.0–8.3 measured checkpoints

- **Wave 8.0 (`0039479`):** Enabled `prune_short_hop_vias_ml` on 2-layer boards (`tier1_2layer`: `28 -> 27` vias, `CP=True`, `0` DRC, `0` drill overlaps in `0.44 s`), added `TaskGoal::PlaneDrop` solving in `window_opt/plane_drop.rs`, and added connected-branch transactional eviction with lazy `Islands::build` plane-split protection (`--p6-window-net-evict`, `window_opt/net_evict/`).
- **Wave 8.1:** Added overflow-safe cropped sub-grid construction (`RoutingGrid::build_roi`, `span_x`/`span_y`) and monotone Coarse-First, Fine-Second fine-pitch (`50–75 µm`) window retries (`--p6-window-fine-pitch`, `window_opt/fine_roi.rs`). On `crabby_1s` (`split_plane_8`), fine-pitch window solving closed an additional open (`fine_roi_accepted: 1`, `4` opens, `0` drill overlaps, `19.5 s`), while preserving `11` and `10` opens (`0` DRC, `0` overlaps) on `antmicro_ddr5_testbed` (`split_m1_fast` and `metal_assisted_dogbone`).
- **Wave 8.2:** Added outer-pour thermal-spoke dogbone candidate scoring (`escape/thermal_cost.rs`), gated on `--thermal-exit-cost > 0` so default `crabby_1s` thermal error counts do not regress while thermal-spoke tuning proceeds.
- **Wave 8.3:** Expanded 2-layer via elimination (`post/via_elim_2l.rs`) with `6 mm` detour slack, partial via reduction (`N -> <N`), two-sweep ordering, and `NetPartition::preserves` Steiner connectivity guards. Remaining `tier1_2layer` vias (`27` vs `12` Freerouting) are 2-net layer-swap pairs (`F.Cu <-> B.Cu` mutual crossings), identifying **joint 2-net layer-swap polish** as Wave 8.4.

### Waves 8.4–8.5 — [paired experiments](../benchmarks/reports/wave84.md)

Keep two-layer swaps and both thermal dogbone experiments opt-in. The bounded swap saved two vias on the small DSN at over twice the process time. Both thermal variants split previously connected pad groups. For same-router experiments, run the KiCad Python pad and thermal identity audit alongside the count audit. Reject newly separated groups and newly starved sites even when aggregate counts improve. Next isolate loss of a required, physically usable spoke before changing the access assignment.

### Wave 8.6 — [minimum thermal spoke experiment](../benchmarks/reports/wave86.md)

Keep the minimum-spoke heuristic experimental. On the fixed strategy, all three control pairs had identical copper and failed clean pass. Before adding further assignment penalties, trace actual routed exits and compare predicted versus KiCad-reported pad and zone identities. Separate blocked spokes from spokes ending in isolated islands.

### Wave 8.7 — [thermal site diagnosis](../benchmarks/reports/wave87.md)

Use optional post-selection thermal traces for diagnosis only. Both strategies created a new fault on a previously supported through pad, with a different failure mechanism per strategy. Prioritize this class of regression separately from existing static deficits. Never subtract inherited findings from clean-pass counts.

### Wave 8.8 — [transactional thermal detours](../benchmarks/reports/wave88.md)

Keep short trace detours experimental. The real controls preserved all copper and accepted no changes. Prioritize a via or short bridge from an isolated spoke island to independently supported copper. Require the exact target identity to disappear after refill without losing existing pad groups.

### Wave 8.9 — [independent thermal anchors](../benchmarks/reports/wave89.md)

Keep the via pass experimental. A lower predicted fault count bought an unnecessary via in the first pilot. Requiring a through-hole thermal without spare spokes avoided this change. Neither control cleared a KiCad finding. Classify combinations of actual blockers before widening the search or moving foreign copper. Retain the identity and partition checks from Wave 8.8.

The blocker audit found eight positions with just one trace obstructing the via. Test an atomic detour and via together on eligible single-trace cases. Reject either edit on its own if the combined guard fails.

### Wave 8.10 — [joint trace and via repair](../benchmarks/reports/wave810.md)

A local detour cleared the proposed via only by colliding with other copper. Protect inferred pairs and clocks before spending the repair budget. Both strategies still have the same open between two front pads on /USB_PG_N. Diagnose access generation, escape assignment and whole-path failure for unrouted two-pad nets. For isolated ground thermals, test a same-layer bridge with no foreign-net displacement. Require pad and thermal identity checks after refill.

### Wave 8.11 — [two-pad retries and thermal bridges](../benchmarks/reports/wave811.md)

Keep both passes experimental. The identical-grid directional tests on both strategies point to a local escape bottleneck. Compare each endpoint against fixed copper alone before committing any new priority rule. Identify exits lost to later copper by net and pad identity. Preserve paired-signal protection and compare both KiCad pad partitions and thermal identities after refill.

### Wave 8.12 — [fixed-copper probes and early routing](../benchmarks/reports/wave812.md)

Early whole-net routing is experimental. It displaced a neighboring via exit and lost pad groups. For /USB_PG_N, distinguish new unconnected fill fragments from splits affecting terminals or existing vias before revising any guard. Compare candidate geometry on a disposable board after KiCad refill. Keep the current protection until verified. For adjacent signal pads, test joint exit choices before committing long traces.

### Wave 8.13 — [contacted-copper plane guard](../benchmarks/reports/wave813.md)

Replaying the rejected `/USB_PG_N` trial on a disposable board confirmed zero KiCad zone, thermal, drill, or geometric regressions (`216 -> 215` opens). Opt-in `--p6-plane-contacted-only` (`GuardMode::ContactedCopper`, default off) ignores uncontacted fill fragments while keeping thermal-site, pad-partition, contacted-group-count, and surviving via/segment cluster checks intact. Without early seeding, both portfolio and `split_plane_6` controls matched Wave 8.7 with zero net, lock, thermal, or zone changes. With `--p6-early-net=/USB_PG_N`, seeding passed `ContactedCopper`, but later routing lost `/CHG_GATE`, `/CHG_OUT`, and `/VBAT` (`3 -> 4` opens) and added three `J4.1` `/CELL_NEG` thermal errors (`4 -> 7`). Keep both switches experimental and investigate local escape reservation or post-route repair instead of unilateral early seeding.

### Wave 8.14 — [KISS/lean refactor and split-plane trace reconnect](../benchmarks/reports/wave814.md)

Refactored `pipeline/verify`, `plane/guard`, `plane/anchor`, `pipeline/retry`, `window_opt/net_evict`, and `plane/tests*` into single-responsibility modules all `<= 200` LOC (26 files including `plane/reconnect.rs` at 199 LOC), deduplicating local ROI search into `pipeline/retry/route.rs`. Opt-in `--p6-plane-reconnect` (default off) changed only `/VBAT_IN` on `crabby_1s` (`lost=[]`, `locks={}`, `changed_zones={}`), left `crabby_face` clean and identical (`CP=True`, `0` reconnects), dropped `split_plane_6` thermal errors `5 -> 4`, and reduced portfolio opens `3 -> 2` while unmasking `J4.2`'s two existing isolated-island thermal errors (`4 -> 6`). Keep experimental; Wave 8.15 targets the `plane/thermal.rs` `outer + width/2` overshoot bug on wide spokes (which caused Rust to predict `0` spokes on `J4.2` even when unrouted).

### Wave 8.15 — [wide-spoke thermal accuracy](../benchmarks/reports/wave815.md)

Fixed wide-spoke `min_extension_nm.max(width / 2)` overshoot and edge-clearance double-counting in `plane/thermal.rs` (196 LOC; all 11 checked thermal/test files `<= 199` LOC, `plane/raster.rs` untouched). All baseline controls (`crabby_1s` portfolio/`split_plane_6`, `crabby_face` `CP=True`, and `port_reconnect`) matched prior waves with zero lost pads, lock changes, thermal diffs, zone diffs, or copper diffs, while predicted thermal risk dropped `46 -> 44` (portfolio) and `35 -> 33` (`split_plane_6`). On `split_plane_6`, `J4.2 F.Cu` now matches KiCad uniquely as `isolated` (`static=3, routed=2`) and `J4.2 In2.Cu` predicts connected (`4/4`), stopping the spurious Wave 8.14 `fixed_reconnect` edit (`reconn: 1 -> 0`). Keep `--p6-plane-reconnect` experimental and off by default; remaining model gaps for Wave 8.16 are `Raster::new`'s `300 µm` opening over-erosion at `min_thickness_nm = 250_000` (`plane/raster.rs`) and `ThermalSupport::finish_pour` skipping single-pad pours connected via cross-layer vias (`plane/support.rs`).

### Wave 8.16 — [cross-layer thermal support and reconnect guard](../benchmarks/reports/wave816.md)

Added `CopperGraph` (`plane/copper.rs`, 188 LOC) uniting islands, overlapping pours, segments, and vias without bridging through pads; deferred single-pad pour exemption in `plane/support.rs`/`islands.rs` until cross-layer groups exist; added `actionable_starved` in `plane/reconnect.rs` (177 LOC) so reconnect rejects traces that expose formerly singleton starved thermal sites; and applied Astra's `plane/thermal.rs` P2 fixes (zero-only `thermal_min_spokes` fallback, board-cutout edge clearance, physical vs extended probe separation with zero-width `tail` continuity check, and exact `seg_in_poly` edge-intersection containment replacing `25_000 nm` sampling). Normalized reversed via spans in `partition.rs` and added fallback pair iteration in `reconnect_task.rs` after Astra low review (0 P0, 1 P1, 2 P2 resolved). On `w816_v2`, `port_base` now predicts `J4.2 In2.Cu` as `(2, True)`, `port_reconnect` no longer regresses thermals `4 -> 6` (`reconn=0`), `fixed_base` predicts `J4.2 F.Cu` as `(3, True)` and drops 1 unnecessary `/VBAT_IN` stitching via (`451 -> 450`), `face_base` and `tanksync_rx` both pass `CP=True`, and `olimex_base` catches `9/14` KiCad thermal errors (all 5 misses are `static=2..3, routed=2`). Next: **Wave 8.17** (`plane/raster.rs` opening quantization).

### Wave 8.17 — [raster opening quantization](../benchmarks/reports/wave817.md)

Extracted `choose_grid` into `plane/raster_grid.rs` (46 LOC) to choose kernel count `k` and `pitch` jointly (`250 µm -> 4 × 62.5 µm = 250.000 µm` instead of `4 × 75 µm = 300 µm`), using binary search under `MAX_CELLS = 1_048_576`, nonpositive validation, and `point_in_polygon` short-circuiting (`plane/raster.rs`, 200 LOC; restored `tests/thermal.rs` to real `250_000` nm; 5 new tests in `tests/raster_tests.rs`, 138 LOC). Across 8 serial multi-board runs (`w817/`), all audited pairs kept `lost=[]`, `gained=[]`, `locks={}`, `th+={}`, `th-={}`, and identical wirelength, while saving unnecessary stitch vias (`port_base`: `463 -> 459`, `fixed_base`: `450 -> 447`, `face_base`: `164 -> 160` at `CP=True`), keeping `tanksync_rx` `CP=True` and `ddr5_base` unchanged (`unconn=12, drc=0`), and reducing predicted thermal risk (`45 -> 38`, `32 -> 29`, `2 -> 1`, `131 -> 129`; `J4.2 F.Cu` now matches KiCad as 2-spoke isolated on `port_base` and 4/4 static on `fixed_base`). Next: **Wave 8.18** (shared candidate-safety validator for `layer_swap_2l` and `plane/stitch.rs`).

### Wave 8.18 — [shared candidate safety & AGENTS.md cleanup](../benchmarks/reports/wave818.md)

Added `post/via_guard.rs` (192 LOC) centralizing through-span, `via_spans_layer`, coincidence/coverage, fixed-aware via-budget, and `PadViaPolicy::{Allow, ForbidSmd, ForbidOwnPad}` checks across `plane/{stitch,anchor,anchor_sites,joint,reconnect}.rs`, `post/stitch.rs` (202 LOC, including Astra low P2 fix requiring span coverage + inner-plane contact in `already_stitched`), `pipeline/retry/{route,shift}.rs` (`too_many_arguments` removed via `CommitCandidate`), `post/layer_swap_2l/` (split into `55–190` LOC submodules, wired `allow_via_in_pad` with `ForbidSmd`), `window_opt/foreign.rs`, and `window_opt/net_evict/` (`plane_guard.rs`, 90 LOC, enforcing strict island-aware `NetPartition::of_with_islands` reduction for plane-bearing hot nets). Astra low review returned 0 P0, 0 P1, 1 P2 (resolved + regression test). All gates passed (`375` Rust, `62` scripts, `72` benchmarks). All 6 matched default board audits (`port_w817`, `fixed_base`, `face_base`, `tanksync_rx_base`, `olimex_base`, `ddr5_base`) matched Wave 8.17 bit-for-bit (`changes=0, locks={}`), and all 6 `face`/`tanksync` KiCad via-in-pad audits reported `center=0, within50um=0`. Opt-in `--p6-layer-swap-2l` passed `CP=True` on `tanksync_tx` (`39 -> 36` vias) and cut vias `14 -> 12` on `tanksync_rx` with 1 `starved_thermal` (`J4.2 B.Cu`), so it remains opt-in. Next: **Wave 8.19** (joint local escape repair for contested endpoints / multi-board open reduction).

### Wave 8.19 — [bounded transactional joint local escape repair](../benchmarks/reports/wave819.md)

Added opt-in, deterministic (no wall-clock deadlines) `--p6-escape-repair` (`pipeline/retry/{cage,escape_tx,escape_repair}.rs`, reusing `connected_mutable_branch`, `ordered_open_pairs`/`make_pair_task`, `search_local_roi_fast`, `via_guard`, and lazy `PlaneGuard`). Helium's rollback tests caught a nested `DrcTxn::commit()` leak, fixed with `DrcTxn::savepoint()`/`rollback_to()`. Astra low review returned 0 P0, 0 P1, 2 P2 (same-net `seg_matches` overlap dedup in `escape_tx.rs` and bounded `BinaryHeap` streaming in `plane/reconnect_task.rs`), both resolved with regression tests. All gates passed (`382` Rust, `62` scripts, `72` benchmarks). Across 9 serial runs over 6 boards (`w819/`), runtime overhead was `+0.02s..+3.65s`, all 8 A/B pairs kept `changes=0, locks={}` (`ovlp=0`), and all 52 target attempts found eligible blockers yet returned `evict_failed`. Keep `--p6-escape-repair` opt-in; next (**Wave 8.20**): add per-stage rejection counters to isolate and fix the dominant `evict_failed` stage on real boards.

### Wave 8.20 — [Voronoi keep-away swap-order and `ForbidSmd` escape repair](../benchmarks/reports/wave820.md)

Instrumented `--p6-escape-repair` (`w820_probe/`: `t_search=98, b_cap=50, budget=23, r_search=17`) and ran a 2×2 truth-table probe (`w820_diag/`: 14/20 sampled `r_search` failures were target-first stealing the blocker's escape corridor, and 2/20 were solvable on `main_grid`). Fixed via `connected_mutable_branch_capped` (`64/16`, keeping `window_opt` at `24/8`), `exclude_smd_pad_vias` + `PadViaPolicy::ForbidSmd`, cross-endpoint blocker pairing + fair `per_target` budget (`MAX_TOTAL_TRIALS=64`), Voronoi-clipped `apply_avoid_zones` in 3-phase `try_joint_trial` (Target-First → `avoid_b` → `swap_order`), and `search_main_grid` fallback (`escape_diag.rs` 124, `escape_step.rs` 174, `escape_tx.rs` 152, `escape_repair.rs` 197). Astra low review returned 0 P0, 0 P1, 3 P2 (all resolved with tests and `+main:` error propagation); all gates passed (`389` Rust, `62` scripts, `72` benchmarks). Across 7 serial runs (`w820_v3/`), `ddr5_er` improved `12 -> 10` opens (`changed_nets=4`, `lost=[]`, `th+=0`, `vip=1->1 added=[]`), matched `ddr5_sp6_base -> ddr5_wo_er` improved `11 -> 7` opens (`changed_nets=9`, `lost=[]`, `vip=1->1 added=[]`), `face_er` stayed `CP=True`, 5 unchanged boards kept `changes=0`, and `PlaneGuard` rolled back 6 real plane/thermal regressions. Keep `--p6-escape-repair` opt-in; **S+ remains open**.

### Wave 8.21 — [pad-edge Voronoi, adaptive ROI ladder, and reused main scratch](../benchmarks/reports/wave821.md)

Simplified `AvoidZone` to exact pad-edge Voronoi (`mask.rs` 198, `escape_diag.rs` 119), raised `MAX_RECONNECT_STEPS` `4 -> 6` (`escape_tx.rs` 175), added an adaptive ROI pitch ladder (`75k -> 50k` or `75k -> 100k -> 125k` on `grid_limit`) + fast-first `try_main_escalate` (`escape_step.rs` 190), and reused one `AStarScratch` across `search_main_grid` calls (`route.rs` 330, `escape_repair.rs` 199). Astra low review returned 0 P0, 0 P1, 2 P2 (`prev_gen` early-exit `visited == 0` guard in `route.rs` and `PadShape::Obb` elongated-pad assertions in `mask.rs`/`escape_repair_v3_tests.rs` 197), both resolved with regression tests. All gates passed (`393` Rust, `62` scripts, `72` benchmarks). Across 7 serial runs (`w821/`), wall-clock `--p6-escape-repair` overhead dropped `-12.9%` to `-58.2%` vs `w820_v3` with bit-exact copper parity (`changes=0`) across all 7 boards (`t_grid=0, r_grid=0, r_search 46 -> 39`), plus post-P2 `w821_final/ddr5_er` parity (`changes={}`, `unconn=10`, `vias=285`, `wl=934.594mm`, `geom=0`, `ovlp=0`). Keep `--p6-escape-repair` opt-in; next (**Wave 8.22**): local sub-branch / partial-window eviction for multi-pad blockers (e.g., `/CHG_OUT`, `+1V1`, `BPIO6`). **S+ remains open**.

### Wave 8.22 (reverted experiment) — [main-grid `AvoidZone` and local sub-branch cut](../benchmarks/reports/wave822.md)

Tested `AvoidZone` + multi-pad `steiner_goal_pads` in `search_main_grid`, `local_mutable_cut` (`3.5 mm` radius, zero-floating-copper closure, `b_fixed`/`b_splits` guards, `MAX_BLOCKER_PADS 6 -> 32`), and `prune_net_spurs_in_txn`. Both Astra low findings (1 P1 shared `EXACT_TOL_NM`, 1 P2 explicit `avoid_cells`/`avoid_cols` membership) were fixed and passed all gates (`399` Rust, `62` scripts, `72` benchmarks). On `benchmarks/runs/w822/`, both DDR5 runs regressed `+1` open (`ddr5_er`: `10 -> 11`, `ddr5_wo_er`: `7 -> 8`, losing `DQ3`'s `evicted=[DQ2] swap_order connected` because partial cuts froze most of 29-seg `DQ2`), with zero gains on the other 5 boards and higher wall-clock overhead on 5/7 runs. **Reverted cleanly to `5050c4a`.** Next (**Wave 8.23**): opt-in `--p6-strict-smd-relocate` targeting small-SMD via-in-pad leaks. **S+ remains open**.

### Wave 8.23 — [strict small-SMD via relocation](../benchmarks/reports/wave823.md)

Added opt-in `--p6-strict-smd-relocate` (default OFF, `flags_off_parity` and `default_phase6_parity` bit-exact) with transactional `DrcTxn` per-task rollback (`post/relocate_strict/{mod,search,tests,tests_guards,tests_plane}.rs`), shared `mark_smd_dead_access` + `route_task_drc_clean_seeded`, hard-blocked SMD via stamps on main grid + fine-ROI `[75k, 50k]` fallback (`exact_stamps=strict_boundary=release_start=true`, `max_cells=300_000`, `Pad` span `<= 12 mm`), full-via `commit_geometry` ownership, shared-via release with physical `removed_vip.saturating_sub(new_phys_vip)` counting, incremental `PlaneGuard` with rule-derived per-plane clearance bounds (`plane/guard/mod.rs`, `plane/raster_grid.rs::raster_pitch`), `post/stitch.rs` `forbid_smd` gating, and strict-first `final_connectivity_rescue`. Three Astra low review rounds concluded with **0 P0, 0 P1**, and the final test-only P2 resolved in `tests_plane.rs` (positive control + `Some("copper_lost N1")`). Across 16 serial A/B KiCad runs (`w823_v3/`, exact `GetEffectivePolygon` VIP audit, holdout excluded), **8/8** pairs kept exact KiCad DRC parity and `ovlp=0`, **5/8** reached `VIP = 0` (`bunny 1->0` `CP=True`, `face 0->0` `CP=True`, `fixed 1->0`, `port 0->0`, `ddr5 1->0`), `bp5` dropped `3->2`, `olimex` stayed `1->1` (`RM2.4.1`), and `cynthion` honestly regressed `13->14` (`IC1.G9`/`C13.1`, `+19.99s` across `portfolio_2_metal`). Keep `--p6-strict-smd-relocate` opt-in; next (**Wave 8.24**): cut `cynthion` `try_fine_roi`/`PlaneGuard` cost, evaluate `GuardMode::ContactedCopper` on `C13.1`, and target preventative Phase-B/C SMD via avoidance or local 1-blocker eviction for boxed-in VIPs. **S+ remains open**.

### Wave 8.24 — [indexed plane rasters, contacted-copper guard, and window-opt VIP ceiling](../benchmarks/reports/wave824.md)

Exposed `DrcEngine::query_segs_in_bbox` / `query_vias_in_bbox` (`saturating_sub` in `LayeredGrid::range`), added `plane/raster_static.rs` (`GridSpec::{point, cut_in}`, `StaticRaster` cached in `PlaneGuard`'s `RefCell<RasterCache>` via `Islands::build_cached`, `max_plane_clearance`, `max_via_drill_excess`), converted `plane/raster.rs` and `plane/thermal.rs` dynamic checks to indexed spatial queries with `.saturating_add(...)` clearance/radius math, switched `post/relocate_strict/mod.rs` to `GuardMode::ContactedCopper` (dropping dead `StrictRelocateCtx.cfg`), tightened `try_fine_roi` (`Pad` `2.0 mm`, `PlaneDrop` `1.5 mm`, `max_cells=180_000`), and added opt-in `forbid_new_smd_vip` (default `false`, wired to `!cfg.allow_via_in_pad && cfg.phase6.strict_smd_relocate`) + `OracleScore::accepts` across all 5 `window_opt` accept paths. Astra low review concluded with **0 P0, 0 P1, 2 P2** (both resolved with saturating arithmetic and an independent full-scan parity test covering odd widths, oversized drills, hole clearance, and extreme `i64::MAX` bounds); all gates passed (`409` Rust, `62` scripts, `72` benchmarks). Across 16 serial A/B KiCad runs (`w824/`, holdout excluded), **8/8** pairs kept exact KiCad DRC parity and `ovlp=0` with **zero regressions**: `cynthion` fixed `13->14` back to `13->13` (`IC1.G9`/`C13.1` eliminated, `vias 945->945`) and cut overhead **5.2×** (`+19.99s → +3.84s`); `bp5` eliminated the `C501.2` leak (`3->2`, `added=[]`, `wl +2.92 mm` vs `+10.29 mm`); `bunny` (`1->0`, `CP=True`) cut overhead **8.5×** (`+956 ms → +112 ms`); `face` (`0->0`, `CP=True`), `fixed` (`1->0`), `port` (`0->0`), and `ddr5` (`1->0`) held `VIP = 0`. Keep `--p6-strict-smd-relocate` opt-in; next (**Wave 8.25**): tackle remaining corpus S+ blockers (opens on `crabby_1s`/`ddr5`/`olimex`/`bp5`/`cynthion`, thermals on `crabby_1s`/`olimex`/`cynthion`, and boxed-in VIPs). **S+ remains open**.

### Wave 8.25 — [O(1) DRC bounds, spatial dynamic stamping, Pass-2 probe memoization, and 13-board baseline](../benchmarks/reports/wave825.md)

Added O(1) `max_rule_clr_nm`, `max_via_drill_r_nm`, and `max_via_drill_excess_nm` bounds on `DrcEngine` (`drc-check/src/lib.rs`, `edit/mod.rs`, `plane/{raster_static,raster,islands}.rs`), factored `StampCtx` + spatial-indexed `stamp_committed_in_window` (`pipeline/dyn_stamp.rs`, removing duplicate code in `pipeline/ripup.rs`) with `worth_spatial` threshold and saturating `span_cells` (`grid-core/src/grid.rs`), clamped non-negative radii/half-widths across `drc-check` insertion/removal/restoration, and added sound `EvictMemo` probe caching (`pipeline/repair/{evict_memo,pass2}.rs`) with `ProbeSig`, `probe_region`, and width/drill-expanded `copper_areas`. Astra low review returned **0 P0, 0 P1, 2 P2** (both resolved with shifted-origin extreme-clearance and negative-diameter via add/rollback/remove parity tests in `dyn_stamp/tests_spatial.rs`, 280 LOC); post-P2 gates passed (`413` Rust, `62` scripts, `72` benchmarks). Across 10 serial core runs (`w825/` vs `w824/`, TankSync holdouts excluded), **10/10** kept **bit-exact** copper/DRC/VIP parity with `-5.3%` to `-13.6%` single-pass wall-clock and `-13.8%` to `-42.2%` `pass2_ms` reductions (`cynthion_base` `53.31s → 46.08s`, `olimex_base` `27.56s → 24.58s`, `ddr5_base` `14.00s → 12.68s`, `ddr5_post_p2` bit-exact `12.17s`). Expanded baselines across 5 new non-holdout boards: `tier1_2layer` (`CP=True`, `27` vias, `swap2l=0`), `rp_micro` (`20` opens, `16` clearance errors, `4` VIP), `raiden` (`25` opens, `0` DRC, `0` VIP in `2.7s`), `openjbod` (`2` opens, `1` skipped SES item), and `glasgow` (`49` opens, `6` skipped SES items). Next (**Wave 8.26**): fix skipped SES items (`openjbod`, `glasgow`), `rp_micro` clearance errors, `raiden` opens, and `tier1_2layer` 2L via excess (`27` vs `12`). **S+ remains open**.

### Wave 8.26 — [KiCad `.kicad_dru` type-condition rules and explicit NPTH metadata](../benchmarks/reports/wave826.md)

Root-caused all 16 `clearance` errors on `rp_micro_a7baf36025` to ignored `A.Type =='Pad' && B.Type =='Track'` (`0.200 mm`) in JLCPCB 2L `.kicad_dru`. Added disjoint `.kicad_dru` leaf-bucket parsing with `(priority N)` + reverse-declaration precedence (`dsn-ses-io/src/dru_types/{mod,parse,apply,hole,tests}.rs`, `81–315` LOC, `dru.rs` `444` LOC), strict structural `parse_same_ref_cond`, explicit `is_npth` metadata (`scripts/kicad_board_io.py`, `grid-core/src/ir.rs`), single-source-of-truth `BoardIR` helpers including exact mixed-size `via_pair_hole_reach_nm` and split PTH same-net / PTH diff-net / NPTH `via_pad_hole_to_hole_nm` (`grid-core/src/type_rules.rs`, `375` LOC), per-layer stamping + `pad.net_id == 0` Section 3 `via_block_bits` scoping (`grid-core/src/grid.rs`, `grid_type_tests.rs` `269` LOC), exact DRC checks (`drc-check/src/{lib,tests_type_rules,tests_type_scopes}.rs`), and typed candidate-to-candidate via validation (`router-cpu/src/geometry/{commit,commit_tests}.rs`). Five Astra low review rounds (`v1`–`v4` + `v4b` delta check) concluded with **0 P0, 0 P1, 0 P2**; post-v4b gates passed (**432** Rust tests, **63** script tests, **72** benchmark tests, release built). Across 8 serial KiCad runs (`w826_final/` vs `w825/`, TankSync holdouts excluded), `rp_micro_base` eliminated all `clearance` violations (`24 → 8` DRC, `clearance 16 → 0`, `unconn=20`, `ovlp=0`, center-inside-SMD-pad `3 → 2`), and **7/7** baseline boards kept **bit-exact** copper parity (`cu_eq=True`, `tier1_base` and `bunny_base` `CP=True`, `fixed_base` `6/5`, `port_base` `3/4`, `raiden_base` `25/0`, `ddr5_base` `12/0`, `cynthion_base` `45/14`). Next (**Wave 8.27**): fine-pitch QFN / perimeter-array detection and tap-port escape. **S+ remains open**.

### Wave 8.27 — [side-independent QFN perimeter detection with stranded-pin gating](../benchmarks/reports/wave827.md)

Replaced corner-column phase-coupled `lattice.rs::fit_perimeter` with side-independent `grid-core/src/package/perimeter.rs` (421 LOC: independent 1D `fit_side`, 2-pad minor-side recovery, opposite-side pitch/phase alignment with `>= 70%` shared-span occupancy, corner dedup, and `interior_thermal_only` / `single_centered_interior` coverage checks), added `PadArray::populated_sides` (`package/mod.rs`, 127 LOC), and gated 3+/4-sided `ArrayKind::Perimeter` via-dogbones in `router-cpu/src/escape/ports.rs` (425 LOC) on `has_near_surface_tap` (at least one active grid-stranded pin). Astra low reviews v1 (`0/0/2 P2`, both resolved) and v2 cleared **0 P0, 0 P1, 0 P2** (2 P3 notes queued for Wave 8.28). Quality gate passed (**442** Rust tests, **63** script tests, **72** benchmark tests, release built, all touched `.rs` files `< 500` LOC). Across 10 serial KiCad runs (`w827_v2/` vs `w826_final`/`w825`, TankSync holdouts excluded), net opens dropped **`188 → 168` (`-20`)**: `raiden_base` **`25 → 7`** (`drc=0`, `np 273 → 0`, `2.80s`), `rp_micro_base` **`20 → 18`**, `drc 8 → 7`, `th 1 → 0` (`np 65 → 0`), `cynthion_base` **`45 → 38`**, `vias 945 → 926`, `VIP 15 → 13`, `-4.5s`, **6/6** controls **bit-exact** (`tier1` `CP=True`, `bunny` `CP=True`, `ddr5` `12/0`, `fixed` `6/5`, `port` `3/4`, `olimex` `28/22`), and `glasgow_base` shifted `49 → 56` (`arr 9 → 8`, `U1` lost accidental partial 2-side `fit_rows` fanout beside BGA-121 `U30`). Next (**Wave 8.28**): Wave 8.27 P3 cleanups, skipped SES items (`openjbod`/`glasgow`), and `raiden`/`rp_micro`/`glasgow` escapes. **S+ remains open**.

### Wave 8.28 — [Routing-only SES import and QFN tap validation](../benchmarks/reports/wave828.md)

The SES writer leaves component placement to the original board. KiCad 10.0.7 skipped zero session items on OpenJBOD and Glasgow, down from seven. All 1,468 footprint records matched the inputs across 11 runs on 10 boards. The perimeter escape check now distinguishes a clamped fallback from a legal tap at the same cell. Copper inventories and DRC summaries matched all 11 baselines. Only Bunny and Tier 1 passed cleanly. **S+ remains open.**

### Wave 8.29 — [Congestion-aware QFN escape repair](../benchmarks/reports/wave829.md)

The opt-in `--p6-qfn-repair` restored GPIO35 on Raiden. With the existing `--p6-plane-contacted-only` switch it restored three connections on Raiden and one on RP Micro. That plane switch alone had no effect on either board. Glasgow stayed at 56 opens. Only Tier 1 and Bunny passed cleanly. The additional search cost keeps the new pass off by default. **S+ remains open.**

### Wave 8.30 — [Reuse local QFN repair grids](../benchmarks/reports/wave830.md)

With contacted-copper checks enabled, median routing time fell 6.4% on Raiden and 35.3% on RP Micro. Peak RSS increased by 114.3 MiB and 18.5 MiB respectively. All seven configurations preserved the previous copper and KiCad results, including the four recovered connections. QFN repair stays opt-in. **S+ remains open.**

### Wave 8.31 — [Bound QFN grid retention and simplify A* bookkeeping](../benchmarks/reports/wave831.md)

With contacted-copper checks enabled, Raiden’s median peak RSS fell from 534.1 to 433.0 MiB and routing took 0.487 s longer. RP Micro stayed near 6.02 s. All ten configurations preserved copper, pad connectivity and KiCad DRC summaries. The cache limit only affects opt-in QFN repair. **S+ remains open.**

### Wave 8.32 — [Skip clear cells during outline construction](../benchmarks/reports/wave832.md)

Across five board outlines and three pitches each, all 8,878,369 cell flags matched the scalar calculation. Median route time with QFN repair and contacted-plane checks fell 5.2% on Raiden and 3.9% on RP Micro. Median peak RSS fell 19.8 MiB on Raiden and rose 4.9 MiB on RP Micro. All ten configurations preserved copper, pad connectivity and KiCad DRC results. Only Tier 1 and Bunny passed cleanly. **S+ remains open.**

### Wave 8.33 — [Reconnect displaced QFN branches](../benchmarks/reports/wave833.md)

Glasgow went from 56 to 54 opens with QFN repair. With contacted-only plane checks, Raiden went from four to two opens and added two isolated copper warnings on the front `+3.3V` zone. KiCad error sites and existing connected pad groups were preserved in all ten configurations. The two switches stay opt-in. **S+ remains open.**

### Wave 8.34 — [Reuse target grids for temporary avoidance](../benchmarks/reports/wave834.md)

The tscircuit and paper comparison led to a smaller change in opt-in QFN repair. Preparing a temporary masked grid was about four times faster on a synthetic fixture. Median board time fell 1.8% on Raiden and 3.1% on RP Micro with both switches. Raiden’s median peak RSS rose 40.8 MiB. Clean passes remain limited to Tier 1 and Bunny. **S+ remains open.**

### Wave 8.35 — [Delay island stitching for contacted-only QFN repair](../benchmarks/reports/wave835.md)

Raiden used three fewer vias and 7.431 mm less wire. RP Micro used one extra GND stitch. All ten configurations retained their open and error counts. All six Raiden `/EN` trials now reach reconnection and fail there. The [roadmap](autorouter-roadmap.md) prioritizes preserving escape access on both sides of each eviction. **S+ remains open.**

### Wave 8.36 — [Give the blocked branch first choice on a repeated QFN route](../benchmarks/reports/wave836.md)

RP Micro connected `21_CS` in three runs with both experimental options. Opens fell from 17 to 16 at a cost of one via and 20.640 mm of wire. The other nine configurations retained their copper. Raiden still has two opens. Only Tier 1 and Bunny passed cleanly. **S+ remains open.**

### Wave 8.37 — [Reach the final repair pass across board families](../benchmarks/reports/wave837.md)

With `--p6-final-masks`, DDR5 went from 12 to 10 opens and OpenJBOD from two to one in three candidate runs each. Both added four vias. Tier 1 and Bunny stayed clean. The option remains experimental. The next plane test should compare refilled pad groups with the internal component count. **S+ remains open.**

### Wave 8.38 — [Prioritize pending pads in plane repair](../benchmarks/reports/wave838.md)

The opt-in reconnect pass avoided 1.188 mm of unnecessary copper on OpenJBOD. Its isolated GND pad is U1.19. C9.2 belongs to the main 147-pad group. None of the six boards gained a connection or a clean pass. **S+ remains open.**

### Wave 8.39 — [Full-width plane escape past one movable via](../benchmarks/reports/wave839.md)

Moving one SDA via 40.3 µm let OpenJBOD connect all 148 GND pads in three runs. XIN stayed fixed. The 11 existing KiCad errors still prevent clean pass. The five other boards retained their copper, including the two clean controls. The repair stays opt-in. **S+ remains open.**
