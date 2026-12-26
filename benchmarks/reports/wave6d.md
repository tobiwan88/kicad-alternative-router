# Wave 6D verification

The 10× goal remains open. The only paired DSN control where both routers passed KiCad DRC and connectivity reached **2.72×**. The promoted configuration also regressed on thermal reliefs in one local control. Keep the opt-out available and isolate the cause before a broader rollout.

## Same DSN, same process clock

Apple M4, KiCad 10.0.7, router a92c5a4, Freerouting 2.6.0 with 10 passes, paired harness c27db31. Each arm received the same frozen DSN with a 240 s process timeout. The importer and KiCad checks were identical and outside the process clock. Three serial repetitions reversed the order each round. Values are median seconds [min, max]. Ratios divide medians. Clean pass requires zero unconnected items, KiCad errors and overlapping drills.

| Control | Wave 6D | Freerouting | Ratio | Opens / DRC, Wave 6D vs FR |
|---|---:|---:|---:|---|
| Two layers | 0.626 [0.625, 0.641] | 1.700 [1.670, 1.752] | 2.72× | 0 / 0 vs 0 / 0 |
| Local face board | 1.039 [1.033, 1.040] | 24.182 [24.017, 24.249] | 23.27× | 2 / 1 vs 11 / 5 |

Neither face-board result passed. The two-layer control used 28 vias with Wave 6D and 12 with Freerouting in the first repetition. A speed ratio alone misses that trade-off.

## Same binary, full KiCad workflow

The control used the same a92c5a4 executable, toggling only `--p6-off`. Three alternating runs gave the same opens and error counts within each arm. Times measure the router subprocess.

| Control | Default seconds | Off seconds | Default opens / DRC | Off opens / DRC |
|---|---:|---:|---:|---:|
| Two layers | 0.448 [0.427, 0.450] | 0.407 [0.385, 0.415] | 0 / 0 | 0 / 0 |
| Local power board | 29.53 [29.33, 29.88] | 34.39 [33.02, 34.79] | 6 / 5 | 7 / 1 |
| DDR5 testbed | 14.57 [14.36, 14.60] | 25.32 [25.30, 25.62] | 12 / 0 | 12 / 0 |

All five default errors on the power board were starved thermals. These runs cannot attribute the regression to any single flag. Next isolate plane stitching and repair scheduling with matched inputs. Use independent held-out boards before drawing conclusions about generalization.

## Exploratory external campaign

Run p6d-final-16 used harness 9d27ac9. All 13 external Freerouting runs timed out after 240 s. Wave 6D had a 300 s wrapper limit and access to KiCad metadata. No external speedup can be computed. Times below come from the per-board process timer `route_wall_ms`, replacing internal solver time in the original summary. Disregard the original mixed-boundary E2E ratios. EE scores are diagnostic values from the original decision engine. They do not override clean pass. DRC counts include inherited issues. Comparing the multiplicity of each error type and description detects changed messages but cannot identify their physical cause.

| Board | Human opens / DRC | Wave 6D opens / DRC | Seconds | Human EE | Wave 6D EE | Vias | Wire mm |
|---|---:|---:|---:|---:|---:|---:|---:|
| glasgow_revC3 | 0 / 4 | 49 / 4 | 31.90 | 5.50 | 5.45 | 661 | 3472.7 |
| buspirate5_rev10a | 0 / 10 | 21 / 10 | 30.98 | 4.20 | 5.46 | 710 | 3208.6 |
| olimex_esp32_poe_m2 | 1 / 11 | 33 / 18 | 31.15 | 4.77 | 3.05 | 317 | 2222.7 |
| cynthion | 0 / 15 | 45 / 14 | 51.49 | 4.98 | 3.67 | 960 | 3367.9 |
| antmicro_ddr5_testbed | 0 / 0 | 12 / 0 | 15.10 | 8.79 | 6.04 | 280 | 899.5 |
| antmicro_lpddr5_testbed | 0 / 5 | 67 / 5 | 89.22 | 5.50 | 4.21 | 780 | 3036.2 |
| h616_ddr3_8l | 0 / 1 | 62 / 54 | 98.82 | 4.48 | 4.13 | 753 | 3247.8 |
| antmicro_jetson_orin_8l | 0 / 25 | 83 / 29 | 124.98 | 5.07 | 3.76 | 1882 | 13144.2 |
| antmicro_sodimm_ddr5_12l | 0 / 13 | 55 / 8 | 73.08 | 5.25 | 5.10 | 1906 | 12177.2 |
| mnt_reform2_mb30 | 0 / 1 | 139 / 1 | 83.46 | 4.98 | 4.00 | 1706 | 15967.3 |
| antmicro_kintex_410t_10l | 7 / 34 | 267 / 26 | 133.46 | 5.02 | 3.50 | 2777 | 18154.8 |
| antmicro_rdimm_ddr5_12l | 7 / 19 | 130 / 21 | 146.79 | 5.26 | 3.96 | 2121 | 15170.4 |
| antmicro_polarfire_som_14l | 1 / 27 | 172 / 25 | 125.82 | 5.24 | 3.40 | 1559 | 6412.8 |

Wave 6D produced 1,135 opens, 215 errors and zero drill overlaps in 1,036.25 s across the external set. Strict passes were 0/13 for Wave 6D and 1/13 for the original boards. The decision engine blocked 12 replacements and preferred the original DDR5 testbed. On the three private boards, strict passes were 2/3 for the full KiCad workflow, 3/3 for the originals and 0/3 for Freerouting. The local face board passed only with the full KiCad workflow.

## H616 optional high-speed check

Comparing p6d-h616-hs-r1 and r2, added meanders rose from 0 to 103 across five groups. Skew errors fell from 52 to 47, gap errors stayed at four, and opens rose from 63 to 64. No group met all targets and no pair was fully coupled. This single comparison supports retaining the opt-in setting. The isolated regression test checks a 0.25 mm target on a feasible geometry.

[Control commands and research](../../docs/wave6d-research.md)
