<p align="center"><img src="assets/icon.svg" width="88" alt="KiCad Alternative Router icon"></p>

# KiCad Alternative Router

A clean-room PCB autorouter built in Rust for KiCad 10. It combines a portable CPU routing engine with an Apple Silicon Metal pathfinder and optimization backend.

## Architecture

| Crate | Role |
| --- | --- |
| `dsn-ses-io` | Reads Specctra DSN and writes SES routing results; handles KiCad design-rule export. |
| `grid-core` | Board model, routing grid, stackup, impedance, and constraint types. |
| `drc-check` | Incremental design-rule checks for candidate copper. |
| `policy-api` | Routing and optimization policy interfaces. |
| `router-metal` | Apple Metal GPU pathfinder and batched local-window solver. |
| `router-cpu` | Portable routing, incremental repair, diff-pair and length-match orchestration. |
| `router-cli` | Command-line interface and KiCad Action Plugin support. |

## Features

- Rust routing engine with an Apple Silicon Metal pathfinder and exact-oracle Metal window optimizer.
- Incremental routing and `--keep-locked` support for preserving existing copper.
- Coupled differential-pair routing and serpentine length matching.
- Stackup-aware impedance solver, strict plane and layer rules, and `--export-dru` for KiCad design rules.
- KiCad 10 Action Plugin integration and standalone CLI.

## S+ release target

The [implementation plan](docs/S-plus.md) defines separate correctness, board-quality and speed checks. Wave 6D is a candidate with a known thermal regression. S+ remains open.

## Wave 6D defaults

The CLI and Rust API enable assigned escape ports, track snapping, fair repair scheduling, crossing probes, plane islands, depth-3 shove and window optimizer v2. Departure-layer limiting and access eviction stay off. Use `--p6-off` for the previous flags-off configuration or individual overrides such as `--p6c-window-v2=false`. High-speed DRU parsing, pair routing and delay tuning remain opt-in with `--dru-hs --p6c-hs-pairs --p6c-tuning-delay`.

Run the external comparison with KiCad 10 and Freerouting 2.6 installed as described by the benchmark harness. Add `--include-local` only when prepared private boards are available under `benchmarks/local_boards/`. Results and per-board decisions stay in `benchmarks/runs/<run-id>/result.json`.

```sh
cargo build --release --bin kicad-router
python3 benchmarks/run_external_benchmark.py --router-bin "$PWD/target/release/kicad-router" --run-id wave6d-default --reuse-prepared
```

See the [next routing experiments](docs/wave6d-research.md) for paired escapes, bus planning and tuning-space allocation.

## Experimental signal repair

For a full KiCad reroute, append `--signal-retry BLOCKER TARGET GRID_UM` to `scripts/kicad_route_e2e.py`. Each request temporarily reroutes one connected, unlocked two-pad signal to close another two-pad signal. Use 0 for automatic pitch. Repeated requests start from the last accepted board. Run with zone refill and KiCad DRC enabled. The option does not support incremental inputs, active compiled constraints or trace export. Choose signals explicitly and check timing separately.

The repair worker uses one `split_m1_fast` strategy with 13 repair rounds. It checks pad connectivity and copper geometry, and rejects new errors or opens. Final board measurements are in `stats` and `drc`. The `signal_retries` array tracks each attempt. See the [DDR5 example](benchmarks/reports/wave75.md).

## Benchmark snapshot

[Wave 6D verification and controls](benchmarks/reports/wave6d.md) found 2/3 local and 0/13 external clean passes. The matched two-layer DSN control reached 2.72× with both routers clean. External Freerouting timeouts preclude a corpus speedup claim. The defaults increased thermal errors on one local board. Use `--p6-off` to compare against the earlier configuration.

The published external benchmark v4 report describes four real-world boards measured on an Apple M4 with KiCad 10.0.7. The router completed all four boards in 34–94 seconds; the report also details DRC and completion gaps and the comparison methodology. See the [full benchmark report](benchmarks/reports/external_benchmark_v4.md) for measurements and caveats.

## Install and run

On macOS, install the KiCad Action Plugin with:

```sh
./integrations/kicad/install_macos.sh
```

Route a board from the command line (the CLI accepts a KiCad board file):

```sh
cargo run --release --bin kicad-router -- board.kicad_pcb
```

For boards with open QFN leads, the experimental `--p6-qfn-repair` option tries surface exits and reroutes nearby traces. It can add substantial runtime. With `--p6-plane-contacted-only`, island stitching follows signal retries and QFN repair so a stitch via cannot occupy the escape first. Explicit `--p6-plane-reconnect` keeps stitching first. See the [KiCad verification results](benchmarks/reports/wave835.md) for trade-offs.

Run `cargo run --release --bin kicad-router -- --help` to see available options. The `skills/kicad-autorouter/` directory contains the companion workflow skill.

## License

Licensed under either [MIT](LICENSE-MIT) or [Apache License 2.0](LICENSE-APACHE), at your option.
