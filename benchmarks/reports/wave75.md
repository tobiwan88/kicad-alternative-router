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

## W75c — local access screening and DQ3

Run with KiCad Python, using a saved W75b six-open board as BOARD. The allow-list is experiment input. Check signal constraints before adding names. The local search uses 25 µm samples, clearance plus radius with 1 µm margin, and a 2.5 mm half-window around each pad.

```sh
python3 benchmarks/signal_access.py BOARD DQ3 CA6 DQ7 DQ4 \
  --allow CA{0..13} DQ{0..7} TEN OTD_CA_A \
  --pitch-um 25 --wire-gap-um 161 --via-gap-um 326
python3 benchmarks/signal_retry.py BOARD target/release/kicad-router CA5 DQ3 --grid-um 75
```

The screen lists inclusion-minimal removals of up to two eligible nets. Both pad centers must reach a possible via or window boundary. An empty list means no sampled solution. A list containing the empty removal means both ends already have local access. Shapes use straight trace capsules, circular vias, bounding boxes for pads, arcs and the board outline, and no zone geometry. The test omits the intervening route and the displaced signals' return paths. On the earlier eight-open board it identified TEN for OTD_CA_A but missed the need to displace CA5 for DQ1. It cannot certify routability or replace KiCad.

On the six-open board the single-net candidates for DQ3 were CA5 and DQ1. CA7 and CA9 failed at auto and 75 µm. Of CA5 and DQ1 at auto, 75 and 100 µm only CA5 at 75 µm passed. Append `--signal-retry CA5 DQ3 75` to the W75b wrapper options. CA5 was also the first blocker displaced for DQ1, so a previously repaired net must remain eligible for later trials.

Three serial incremental runs from the three W75b outputs yielded five opens, 292 vias and 976.194 mm each. Fresh CLI refills found zero violations. Independent saved-board checks preserved 479 assigned pad UUIDs on 224 nets, all 113 GND pads connected, identical rule sidecars and zero drill overlaps. Only CA5 and DQ3 changed copper and only DQ3 merged groups. There was no locked copper in these inputs. CA6, DQ4, DQ7, DQS_P and TDQS_N remain open.

On the third five-open result, run e.g. `python3 benchmarks/signal_retry.py BOARD target/release/kicad-router DQ5 DQ7 --second-blocker DQ6 --grid-um 75`. The two-blocker experiment is confined to the benchmark. DQ5 + DQ6 for DQ7 lost connectivity at both auto and 75 µm. CA2 + CA4 and CA4 + CA8 for CA6 kept five opens at auto and lost connectivity at 75 µm. All six attempts were rejected. DQ4 had no candidate within the allow-list. Keep the paired signals protected. The next experiment should preserve the existing paths outside the blocked pad exits.

At 250 µm the diagnostic missed both DQ7 and CA6 candidates. Coarse sampling can also jump diagonally across a clearance barrier. Holes and cutouts require independent checks.

One fresh full wrapper run from the unrouted input reproduced the same track and via inventory as the first incremental result. Its independent CLI refill found the same five opens and zero violations under the project's configured rules. Observed router time was 15.779 s and end-to-end time 42.408 s. This single diagnostic run cannot establish a speed ratio or a clean pass. The DRC reader now rejects incomplete top-level arrays and missing or unknown violation severities, which previously could yield false clean results.

## W75d — coordinated CA6 and DQ7 escapes

This is a board-specific replay on three W75c outputs. The saved CA6 geometry and DQ lane assignment were selected manually. Only the incremental CA6 search and the sampled paths between assigned DQ exits are computed at replay time. Keep this experiment outside router defaults.

Run from the root with KiCad Python and a separate interpreter with NumPy. BOARD is the five-open W75c output with its rule sidecars. NEW_DIRECTORY must not exist. Rejected stages may leave files for inspection. Only a successful exit and the final JSON report indicate that all checks passed.

```sh
/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/Current/bin/python3 \
  benchmarks/ddr5_escape.py BOARD target/release/kicad-router NEW_DIRECTORY \
  --python "$(command -v python3)"
```

The [CA6 edits](../ca6_escape.json) use exact nanometer coordinates for 120 µm traces and 450/150 µm vias. Four vias on CA0, CA2 and CA4 move. Two back-layer detours on CS_N and /DDR5/R_ALERT_N preserve clearance. Staging alone kept all five opens. On this same staged geometry the 114.3 and 75 µm controls each kept five opens. At 50 µm only CA6 changed, connecting both pads with three new vias.

The [DQ experiment](../ddr5_lane.py) reassigns two existing connector exits and a section of the original DQ6 route. Seven single-layer searches use 25 µm sampling. The updated DQ5, DQ6 and DQ7 have one, two and three vias respectively, versus seven total on the two previously routed nets. The sampled search checks points and pad bounding boxes. Continuous clearance and actual connectivity require the independent saved-board checks.

| Saved stage | Opens | Vias | Planar mm |
|---|---:|---:|---:|
| Staged exits | 5 | 292 | 976.151 |
| CA6 connected | 4 | 295 | 994.180 |
| DQ7 connected | 3 | 294 | 1007.423 |

Three serial replays produced identical track and via inventories at each stage. All nine stage refills had zero reported violations and the drill audits passed. The independent audit retained 479 assigned pad UUIDs on 224 nets including all 113 connected GND pads. Only CA6 and DQ7 merged groups. DQ4, DQS_P and TDQS_N remain open. No clean pass. Observed replay times were 13.042, 13.183 and 13.210 s excluding the original route, manual exploration and earlier repairs. No speed comparison is justified.

**Quality hold.** The shifted CA0 annulus clears its own circular U1.J4 pad by only 1.116 µm. DQ6 uses 12.078 mm of In4.Cu. In a 25 µm centerline sample, 40 of 478 points lacked underlying In3.GND fill. All nine assigned zone fills retained one outline each. That count cannot prove a continuous return path. Check timing, skew, pair geometry and reference continuity before considering promotion.

## W75e — preliminary DQ4 feasibility

Single exploratory run on W75d replay 1, outside the tracked replay. A shift of /DDR5/R_ODT_CA_A on In2.Cu freed a dogbone at (152.418, 82.449) mm. The first x position 152.428 gave only 96 µm clearance to C4. Whole-net retries of CA7, CA9 or CA13 failed at 50 µm. Moving the CA9 connector via to (150.080, 96.220) mm preserved the other signals but the 50 and 75 µm incremental controls still left three opens.

The sampled direct In4.Cu route closed DQ4 but split VDD. Reject that candidate. An earlier transition from In4.Cu to In2.Cu at (158.873, 86.774), then to B.Cu at (150.723, 94.699), left DQS_P and TDQS_N open. Refill and drill checks passed. The pad audit across 224 nets found only the DQ4 merge. Only DQ4, CA9 and /DDR5/R_ODT_CA_A copper changed. The 33.562 mm DQ4 detour with three vias raises the totals to 1040.966 mm and 297 vias. This is poor length matching. Keep this scratch result out of the three-run evidence. Next shorten the path, add a reproducible experiment and recheck plane continuity and pad groups independently.

### W75e repeated shorter path

Run with the W75d dq7.kicad_pcb and matching project files. Use a fresh directory per run. As in W75d, discard results on nonzero exit.

```sh
/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/Current/bin/python3 \
  benchmarks/dq4_escape.py BOARD NEW_DIRECTORY --python "$(command -v python3)"
```

The [diagnostic replay](../dq4_escape.py) matches the original track endpoints before moving CA9. Its original back trace ends off-center inside the via. The In2.Cu detour and three via locations are manual inputs. Single-layer searches connect them at 25 µm pitch. Shifting the In4.Cu transition to (158.973, 89.899) mm cut DQ4 from 33.562 to 32.766 mm. A further variant with 28.706 mm of sampled trunk gave four opens after refill and was rejected.

Three serial replays on the three W75d candidates each left only DQS_P and TDQS_N open, with zero other reported DRC errors or drill overlaps. Each had 297 vias and 1040.170 mm of planar copper. The guard checks assigned zone identities, layers and filled outline counts as well as the existing pad and copper checks. The DQ4 detour still exceeds twice the planar length of DQ7. No timing, length-matching or clean-pass claim.

Independent API refill on all three outputs found 22 VDD pads in one group, all nine assigned fills with one outline each, and 479 assigned pads with only DQ4 groups merged. The first output had 31/683 In2.Cu and 30/416 In4.Cu centerline samples without adjacent zone fill. The C4.1 bounding-box gap was 106 µm. Reference coverage remains unresolved.

## W75f — separate strobe pairs

Pad functions identify two pairs. DQS_P connects J1.201 to U1.C4 (DQS_T), paired with DQS_N on J1.199 and U1.D4 (DQS_C). TDQS_N connects J1.164 to U1.D8 (TDQS_C), paired with TDQS_P on J1.166 and U1.C8 (TDQS_T). The original layout measured about 20.404 mm planar and two vias per member. That reference does not establish a timing specification. Via barrels are excluded from these lengths.

Use a W75e dq4.kicad_pcb with its project files and an unused output directory.

```sh
/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/Current/bin/python3 \
  benchmarks/dq4_escape.py BOARD NEW_DIRECTORY --python "$(command -v python3)" --dqs
```

The [local edits](../dqs_escape.json) move a GND via near the connector, adjust RESET_N and redirect five In2.Cu segments of DQS_N. Five manually selected DQS_P via positions delimit sampled searches. Three serial replays left only TDQS_N open, with zero other reported KiCad violations and no drill overlaps. Each yielded 302 vias and 1063.634 mm of planar copper. A separate refill audit confirmed that only DQS_P merged groups across 479 assigned pads, all 113 GND and 22 VDD pads remained connected, and all nine assigned fills retained a single outline. The W75e control still reproduced 1040.170 mm and 297 vias.

DQS_P is 23.302 mm with five vias versus 20.536 mm with four on DQS_N. One exploratory alternative using In4.Cu yielded 18.537 mm with three vias, also leaving one open. Keep that variant outside the repeated evidence pending reference-plane checks. Neither result proves matched delay or coupling.

The access screen now uses circular geometry on single-layer circular pads. Connector access for TDQS_N still requires moving CA12 or TDQS_P in the 25 µm model. Removing TDQS_P and incrementally routing at 75 and 50 µm failed to preserve connectivity in both trials. A joint TDQS experiment with two vias per member on In4.Cu connected both signals but split the VDD fill into five outlines. It left four supply opens and DQS_P open on the W75e input. Reject it. Explore shorter crossings with paired transitions and continue to check VDD after every refill.
