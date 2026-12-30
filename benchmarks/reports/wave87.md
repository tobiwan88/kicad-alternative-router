# Wave 8.7 — thermal diagnosis after routing

Use the optional `--trace-thermals` flag. After portfolio selection Rust rebuilds static and final copper and records pad and plane indices, layer, net, location, minimum and available spokes and predicted island isolation. Rebuilding adds diagnostic time. Exclude these runs from speed comparisons.

For each disposable output run KiCad Python with `benchmarks/thermal_trace.py output.kicad_pcb report.json`. The checker refills with KiCad, validates counts and maps finding UUIDs to pads and zones. The Rust link uses reference, pad number, net, layer, priority and center. It rejects ambiguous findings and stale paths or post-edit reports. The fallback is not a permanent UUID mapping or a content hash. Overlaid pads J3.A1 and J3.B12 have different identities.

## Local diagnostic runs

Prepared crabby_1s, one run each with KiCad refill. Use the same options as [Wave 8.6](wave86.md) for the fixed arm without the dogbone option and [the portfolio diagnostic](wave84.md#post-guard-portfolio-diagnostic) for the other. Add `--router-arg=--trace-thermals` to both E2E calls. Independently run KiCad DRC with refill and all severities on a copy of the unrouted board including the project and rules.

| Strategy | Opens | Thermal errors | Other errors | Drill overlaps | Vias | Wire mm | Rust predicted sites |
|---|---:|---:|---:|---:|---:|---:|---:|
| split_plane_6 | 6 | 5 | 0 | 0 | 451 | 2131.773 | 35 |
| Portfolio, split_plane_8 | 3 | 4 | 0 | 0 | 463 | 2311.211 | 46 |

Neither passed. All reported thermal findings mapped uniquely among 249 modeled pad-zone contacts per run. Rust overpredicts faults and misclassifies J4.2 on the fixed arm as insufficient spokes where KiCad reports isolated copper. Do not rank candidates by the raw total.

The stripped input has eight KiCad thermal errors. Comparing layer and sorted pad/zone UUID pairs shows three persist in both outputs (J3.A1, J3.B12, U5.10). Five disappear. The fixed arm adds J4.2 and J6.4. The portfolio adds only J6.4. These are input-state findings, not waivers or evidence of errors on the original routed layout.

J6.4 is the first local regression target. Rust predicts three static spokes, one final spoke on the fixed arm and two with isolation on the portfolio. KiCad agrees on the two failure categories. Protect initially supported pad sites during local copper edits and distinguish lost spokes from unsupported islands. Use an all-net partition audit and no new thermal identities before accepting repairs. Existing static deficits need constructive same-net exits. Keep board identifiers out of solver logic.
