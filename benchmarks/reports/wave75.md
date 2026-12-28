# Wave 7.5a — incremental signal repairs

Start from W74e split_m1_fast with both ground connections repaired. The five incremental controls used requested pitches auto, 90, 75, 60 and 50 µm. Grid snapping produced 114.3, 100, 75, 60 and 50 µm respectively. All retained the same copper and eight opens. Each used one strategy and 13 fixed repair rounds. A grid pitch change by itself did not close a connection.

A 25 µm sampled search with pad bounding boxes, trace capsules and through-via clearance masks found no accessible via from the J1 ends of DQ1 and DQ3. Temporarily excluding CA5 exposed paths in that model. Excluding TEN similarly exposed a path from J1.206. The sampled search was exploratory. The following acceptance checks use actual KiCad refill.

Run with KiCad Python from the repository root, substituting the W74e output for BOARD.

```sh
/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/Current/bin/python3 benchmarks/signal_retry.py BOARD target/release/kicad-router CA5 DQ1 --then TEN OTD_CA_A 75
```

The benchmark uses temporary copies. Each step removes one unlocked, connected two-pad net and runs the existing Rust router in incremental mode. It checks all assigned pad groups before and after refill, original copper outside the two named nets, locked copper and the requested target. A rejection keeps the previous board for subsequent steps. Only the diagnostic report is returned. Blocker selection is manual and timing remains unverified.

| Step | Actual pitch µm | Opens | Vias | Planar mm |
|---|---:|---:|---:|---:|
| W74e input | 114.3 | 8 | 284 | 933.290 |
| Reroute CA5 and connect DQ1 | 114.3 | 7 | 287 | 945.932 |
| Reroute TEN and connect OTD_CA_A | 75 | 6 | 288 | 959.130 |

CA5 shortened by 0.299 mm and TEN by 2.185 mm. DQ1 added 12.940 mm and OTD_CA_A added 15.383 mm. Existing DQS, TDQS and CLK copper was unchanged. No compiled pair groups were present. The 75 µm CA5 control rerouted CA5 without closing DQ1 and was rejected. Applying the same pitch everywhere is not supported by these runs.

The independent code review also found that the incremental connectivity check could mistake two thin separated pads for touching copper by using a bounding radius for the second pad. The regression fixture uses 350 × 2500 µm pads at 500 µm pitch. Exact pad contact now decides connectivity after conservative culling. The original DDR5 controls already recognized all eight tasks. This correctness fix does not explain the gains from deliberate rip-up.

The two-step command produced identical JSON on the three W74e outputs pair1, pair2 and pair3 using the rebuilt router. Both steps preserved prior connectivity on all 224 assigned nets, with zero KiCad errors, hole warnings or drill overlaps. Six opens remain (CA6, DQ3, DQ4, DQ7, DQS_P and TDQS_N). No clean pass or speed claim. These are repeated tests within one family.

## W75b — publish accepted signal repairs through the wrapper

For the W74e DDR5 input, append the following options to the KiCad wrapper. The signal requests run after both ground repairs. A grid value of 0 requests automatic pitch.

```sh
--portfolio 1 --router-arg=--policy-arm=split_m1_fast --router-arg=--p6-fixed-rounds=13 \
--router-arg=--p6-final-masks --bridge-retry J1.195 J1.196 --bridge-retry J1.184 J1.180 \
--signal-retry CA5 DQ1 0 --signal-retry TEN OTD_CA_A 75
```

A fresh control without the signal options yielded eight opens. Replacing the second request with `--signal-retry CA5 DQ1 75` deliberately retried a now-connected target. The worker rejected this request and the wrapper published the earlier candidate with seven opens. Only CA5 and DQ1 copper changed relative to the control.

The child processes stage boards in temporary directories, using the parent's selected project rules. Only accepted boards advance the sequence. The measured route time includes child router times returned in attempt reports. End-to-end time additionally includes KiCad startup, connectivity audits, refills and failed attempts. Child retries use the benchmark strategy and pitch settings described above. These experiments do not establish timing or a speedup.

Three fresh full runs with both requests yielded six opens, 288 vias and 959.130 mm of track each. After the first run, additional worker-report validation was enabled for the final two. Independent refill and drill audits found zero violations or overlaps. All prior pad groups on 224 assigned nets survived. Only DQ1 and OTD_CA_A merged pad groups. Only CA5, DQ1, TEN and OTD_CA_A changed track/via inventory. All 113 ground pads remained connected. All three candidates fail clean pass. Observed end-to-end times ranged from 33.17 to 34.16 s against one 16.59 s control. Tests overlapped part of the series, so these are diagnostic timings.
