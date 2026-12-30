# Waves 8.4 and 8.5 — two-layer swaps and thermal access

Local M4, release builds from 7019e5d with working changes. Each comparison used alternating cold processes, three attempts per arm, a 240 s timeout, matching prepared inputs and independent KiCad checks. Times are median router process seconds. No holdouts. Input and binary digests are recorded in the local run manifests.

## 8.4 — two-layer swaps

The previous unrestricted development pass reduced the KiCad workflow to 16 vias but grew wire to 422.095 mm. The new pass freezes each net's mutable wire length before any edit, caps cumulative growth at 5%, allows at most 2 mm of group growth per saved via and limits trials to 32. It protects compiled differential pairs and length groups. Exact touched-pad partitions and rasterized foreign-pour checks guard commits. The raster only approximates refill.

| Run | Arm | CP | Vias | Wire mm | Seconds |
|---|---|---:|---:|---:|---:|
| w84-a-swap | KiCad default | 3/3 | 27 | 368.147 | 0.525 |
| w84-a-swap | KiCad swap | 3/3 | 27 | 368.147 | 1.107 |
| w84-a-swap-dsn | DSN default | 3/3 | 27 | 378.467 | 0.637 |
| w84-a-swap-dsn | DSN swap | 3/3 | 25 | 378.129 | 1.376 |
| w84-a-dsn | DSN default | 3/3 | 27 | 378.467 | 0.643 |
| w84-a-dsn | Freerouting 2.6 | 3/3 | 12 | 405.631 | 1.637 |

All 18 tier1_2layer outputs had zero opens, thermal errors, other DRC errors and overlapping drills. Equal-DSN default speedup was 2.55× on this board. Both Rust variants exceed the via budget. Keep the swap opt-in. The next speed experiment should eliminate redundant whole-net searches before expanding the trial budget.

Reproduce with a fresh ID per mode and the same release executable. Run one command at a time.

```sh
python3 benchmarks/paired_controls.py --mode swap --run-id "$ID" --router-bin target/release/kicad-router --repeat 3 benchmarks/corpus/tier1_2layer
python3 benchmarks/check_controls.py "benchmarks/runs/$ID"
"$KICAD_PYTHON" benchmarks/check_pair_pads.py "benchmarks/runs/$ID"
```

Repeat with swap-dsn for direct interchange. Use dsn for the Freerouting comparison and omit the same-router pad audit there.

The separate refill audit checked all 12 pad-bearing nets in the six same-router pairs. No previously connected pad group split.

## 8.5 — isolate thermal escape scoring

The two candidate policies use the same physical spoke geometry as the island model. Only the raster model extends a short spoke by a full coarse cell. In both tests the policy arm is split_plane_6, the thermal grid surcharge is zero and each output is checked with KiCad. The control audit requires one matching policy arm on every attempt. The pad audit uses KiCad UUID partitions on every named pad-bearing net and distinguishes newly starved sites by layer, zone and pad.

```sh
python3 benchmarks/paired_controls.py --mode thermal --policy-arm split_plane_6 --run-id "$ID" --router-bin target/release/kicad-router --repeat 3 benchmarks/local_boards/crabby_1s
python3 benchmarks/check_controls.py "benchmarks/runs/$ID"
"$KICAD_PYTHON" benchmarks/check_pair_pads.py "benchmarks/runs/$ID"
```

Repeat with thermal-fixed and a fresh ID. The expanded mode can inspect up to 24 candidates and six per quadrant. The fixed mode reranks only existing sites with a stable sort after row jog generation. Both preserve the zero-cost default when the option is absent.

| Run | Arm | CP | Opens | Starved | Vias | Wire mm | Seconds |
|---|---|---:|---:|---:|---:|---:|---:|
| w85-a-thermal | Control | 0/3 | 6 | 5 | 451 | 2131.773 | 24.732 |
| w85-a-thermal | Expanded | 0/3 | 7 | 5 | 461 | 2185.780 | 15.423 |
| w85-b-fixed | Control | 0/3 | 6 | 5 | 451 | 2131.773 | 24.792 |
| w85-b-fixed | Fixed | 0/3 | 6 | 6 | 432 | 2122.761 | 22.840 |

All 12 outputs had zero overlapping drills and zero non-thermal errors. Neither experiment produced a clean time pair. Never promote either. The expanded run split previously connected groups on /LX and /VBAT in every pair despite closing /RR_C in the inspected first pair. It introduced three new thermal sites in every pair despite unchanged thermal counts. The fixed run lost groups on /GND, /RM_C and /RR_F every time and introduced two new thermal sites while removing one. Each audit covered 129 pad-bearing nets per board.

## Guard changes after the trials

A shared Rust guard now checks all plane nets before committing a two-layer swap or a successful experimental window net eviction. The earlier eviction filter sampled only midpoints of new inner-layer traces. It missed outer pours, vias and long crossings. The guard now compares starved pad and pour identities, island counts and pad partitions. Two synthetic cases exercise a via cutting a narrow neck and a thermal defect moving between layers at constant count. This guard acts on local transactions. It cannot undo global changes caused by early dogbone assignment.

Next, measure available spokes on static copper before penalizing an escape. Preserve stable ordering for equal risks and compare pad partitions and thermal identities after refill. Independent clean board families, timing evidence and quality limits remain open.

## Post-guard portfolio diagnostic

The single-arm smoke test with split_plane_8, 16 maximum iterations, fine pitch and net eviction yielded six opens and six thermal errors. The earlier W8.1 log had four arms, eight observed iterations and ten chain merges. Its complete original invocation is unknown. Neither run reached the eviction guard because all eviction attempts failed to find a path. The difference cannot be attributed to the guard.

A separate three-run diagnostic on the final release used automatic portfolio selection and the following settings. These are exploratory repetitions without a paired reference or a speed claim.

```sh
python3 scripts/kicad_route_e2e.py benchmarks/local_boards/crabby_1s/unrouted.kicad_pcb \
  --router-bin "$PWD/target/release/kicad-router" --max-iter 8 --allow-drc-fail \
  --router-arg=--p6-window-net-evict --router-arg=--p6-window-fine-pitch \
  --router-arg=--p6-window-merge-chains --router-arg=--p6-window-pin-vias \
  -o "$OUT.kicad_pcb" --report-json "$OUT.json"
```

All three runs selected split_plane_8, with 3 opens, 4 thermal errors, no other errors or drill overlaps, 463 vias and 2311.211 mm wire. Median process time was 19.037 s. Each accepted one fine-pitch repair. Both attempted evictions per run failed before plane validation. CP was 0/3. The second and third reports include the new initial_search field with explicit iteration limit, requested portfolio, threads, backend, policy and search flags. The wrapper reports how many extra router tokens it omitted.

Reject this configuration for promotion. Refill and UUID partition comparison on all three outputs found new splits on /R_Y and /VBAT_IN against both the W8.1 saved layout and the W8.5 fixed-strategy control. Relative to W8.1 two thermal sites were new. Relative to the W8.5 control there were no new thermal sites. These cross-configuration comparisons identify lost connections, without isolating the causal option.
